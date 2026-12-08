package me.shind0.carrotweb;

import android.app.Activity;
import android.content.ClipData;
import android.content.Intent;
import android.net.Uri;
import android.provider.MediaStore;
import android.webkit.CookieManager;
import android.webkit.ValueCallback;
import android.webkit.WebChromeClient;
import android.webkit.WebView;
import android.widget.Toast;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.UUID;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/** System document/camera UI for the selected Carrot page. No JavaScript bridge or storage permission. */
final class WebFiles extends WebChromeClient {
  static final int PICK = 51, CAPTURE = 52, SAVE = 53, MAX_BYTES = 8 * 1024 * 1024;
  interface Current { boolean accepts(Uri uri); }
  private final Activity activity;
  private final WebView web;
  private final Current current;
  private final ExecutorService worker = Executors.newSingleThreadExecutor();
  private ValueCallback<Uri[]> chooser;
  private Uri camera;
  private byte[] pendingSave;
  private boolean busy, closed;
  private int epoch;
  private int awaiting;
  WebFiles(Activity activity, WebView web, Current current) { this.activity=activity; this.web=web; this.current=current; }
  private boolean trusted() { return !closed && web.getUrl()!=null && current.accepts(Uri.parse(web.getUrl())); }
  private void notice(String ko, String en) { if (!closed) Toast.makeText(activity, UiText.get(ko,en), Toast.LENGTH_LONG).show(); }

  @Override public boolean onShowFileChooser(WebView view, ValueCallback<Uri[]> callback, FileChooserParams params) {
    if (!trusted() || chooser != null || busy || awaiting!=0) { callback.onReceiveValue(null); return true; }
    chooser=callback;
    try {
      boolean image=false;
      for (String type:params.getAcceptTypes()) if (type != null && type.startsWith("image/")) image=true;
      if (params.isCaptureEnabled() && image) {
        discardCamera();
        File dir=new File(activity.getCacheDir(),"captures"); dir.mkdirs();
        File file=new File(dir,"qr-"+UUID.randomUUID()+".jpg");
        if (!file.createNewFile()) throw new java.io.IOException();
        camera=Uri.parse("content://me.shind0.carrotweb.captures/"+file.getName());
        Intent intent=new Intent(MediaStore.ACTION_IMAGE_CAPTURE).putExtra(MediaStore.EXTRA_OUTPUT,camera)
          .addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION | Intent.FLAG_GRANT_WRITE_URI_PERMISSION);
        intent.setClipData(ClipData.newRawUri("QR photo",camera));
        awaiting=CAPTURE; activity.startActivityForResult(intent,CAPTURE);
      } else {
        Intent intent=new Intent(Intent.ACTION_OPEN_DOCUMENT).addCategory(Intent.CATEGORY_OPENABLE)
          .setType(image ? "image/*" : "*/*");
        intent.putExtra(Intent.EXTRA_ALLOW_MULTIPLE, params.getMode()==FileChooserParams.MODE_OPEN_MULTIPLE);
        awaiting=PICK; activity.startActivityForResult(intent,PICK);
      }
    } catch (Exception e) { awaiting=0; finishChooser(null); discardCamera(); notice("파일 선택 또는 카메라 앱을 열 수 없어요.","Could not open the file picker or camera app."); }
    return true;
  }
  private void finishChooser(Uri[] uris) { ValueCallback<Uri[]> callback=chooser; chooser=null; if (callback!=null) callback.onReceiveValue(uris); }
  private void discardCamera() {
    if (camera==null) return;
    activity.revokeUriPermission(camera,Intent.FLAG_GRANT_READ_URI_PERMISSION | Intent.FLAG_GRANT_WRITE_URI_PERMISSION);
    try { CaptureProvider.file(activity,camera).delete(); } catch (Exception ignored) {}
    camera=null;
  }
  boolean result(int code,int result,Intent data) {
    if (code!=PICK && code!=CAPTURE && code!=SAVE) return false;
    if (code!=awaiting) return true;
    awaiting=0;
    if (code==PICK || code==CAPTURE) {
      Uri[] values=null;
      if (chooser!=null && trusted() && result==Activity.RESULT_OK) {
        if (code==CAPTURE && camera!=null) {
          try { if (CaptureProvider.file(activity,camera).length()>0) values=new Uri[]{camera}; } catch (Exception ignored) {}
        } else if (code==PICK) values=FileChooserParams.parseResult(result,data);
        if (values!=null) for (Uri uri:values) {
          if (uri==null || !"content".equals(uri.getScheme()) || (code==PICK && uri.getAuthority()!=null && uri.getAuthority().startsWith(activity.getPackageName()))) { values=null; break; }
          try (InputStream in=activity.getContentResolver().openInputStream(uri)) { if (in==null) { values=null; break; } }
          catch (Exception e) { values=null; break; }
        }
      }
      finishChooser(values);
      if (code==CAPTURE && camera!=null) {
        activity.revokeUriPermission(camera,Intent.FLAG_GRANT_READ_URI_PERMISSION | Intent.FLAG_GRANT_WRITE_URI_PERMISSION);
        if (values==null) discardCamera();
        // Successful images live until navigation/close, so WebView can finish reading them.
      }
      return true;
    }
    if (code!=SAVE) return false;
    byte[] bytes=pendingSave; pendingSave=null;
    if (bytes==null || result!=Activity.RESULT_OK || data==null || data.getData()==null || !"content".equals(data.getData().getScheme()) || !trusted()) { busy=false; return true; }
    Uri destination=data.getData();
    worker.execute(() -> {
      boolean success=false;
      try (OutputStream out=activity.getContentResolver().openOutputStream(destination,"wt")) {
        if (out==null) throw new java.io.IOException(); out.write(bytes); success=true;
      } catch (Exception ignored) {}
      final boolean saved=success;
      activity.runOnUiThread(() -> { busy=false; if (saved) notice("파일을 저장했어요.","File saved."); else notice("파일을 저장하지 못했어요. 다시 시도해 주세요.","Could not save the file. Please try again."); });
    });
    return true;
  }
  static byte[] png(String url) throws Exception {
    String prefix="data:image/png;base64,";
    if (!url.startsWith(prefix) || url.length()>MAX_BYTES*4/3+100) throw new java.io.IOException("Invalid PNG");
    byte[] bytes=android.util.Base64.decode(url.substring(prefix.length()),android.util.Base64.DEFAULT);
    byte[] signature={(byte)137,80,78,71,13,10,26,10};
    if (bytes.length<signature.length || bytes.length>MAX_BYTES) throw new java.io.IOException("Invalid PNG");
    for (int i=0;i<signature.length;i++) if (bytes[i]!=signature[i]) throw new java.io.IOException("Invalid PNG");
    return bytes;
  }
  void download(String url,String suggestedName) {
    if (!trusted() || busy || chooser!=null || awaiting!=0) return;
    boolean image=url.startsWith("data:image/png;base64,");
    Uri uri=Uri.parse(url);
    if (!image && (!current.accepts(uri) || !"/download/params_backup.json".equals(uri.getPath()) || uri.getQuery()!=null)) {
      notice("이 파일은 외부 브라우저에서 다운로드해 주세요.","Download this file in your browser."); return;
    }
    busy=true; final int token=epoch;
    String cookie=image ? null : CookieManager.getInstance().getCookie(url);
    worker.execute(() -> {
      byte[] bytes=null;
      try { bytes=image ? png(url) : fetch(url,cookie); } catch (Exception ignored) {}
      final byte[] ready=bytes;
      activity.runOnUiThread(() -> {
        if (closed || epoch!=token || !trusted()) return;
        if (ready==null) { busy=false; notice("백업 파일을 읽지 못했어요. 연결을 확인해 주세요.","Could not read the backup. Check the connection."); return; }
        pendingSave=ready;
        String name=image ? safePngName(suggestedName) : "params_backup.json";
        try { awaiting=SAVE; activity.startActivityForResult(new Intent(Intent.ACTION_CREATE_DOCUMENT).addCategory(Intent.CATEGORY_OPENABLE)
          .setType(image ? "image/png" : "application/json").putExtra(Intent.EXTRA_TITLE,name),SAVE); }
        catch (Exception e) { awaiting=0; pendingSave=null; busy=false; notice("저장 위치 선택창을 열 수 없어요.","Could not open the save dialog."); }
      });
    });
  }
  static String safePngName(String name) {
    return name!=null && name.length()<=100 && name.matches("[A-Za-z0-9가-힣_. -]+\\.png") ? name : "carrot-qr.png";
  }
  static byte[] fetch(String url,String cookie) throws Exception {
    HttpURLConnection connection=(HttpURLConnection)new URL(url).openConnection();
    connection.setConnectTimeout(10000); connection.setReadTimeout(15000); connection.setInstanceFollowRedirects(false);
    if (cookie!=null) connection.setRequestProperty("Cookie",cookie);
    try {
      if (connection.getResponseCode()!=200 || connection.getContentLengthLong()>MAX_BYTES) throw new java.io.IOException("Download failed");
      try (InputStream in=connection.getInputStream(); ByteArrayOutputStream out=new ByteArrayOutputStream()) {
        byte[] buffer=new byte[8192]; int n;
        while ((n=in.read(buffer))!=-1) { if (out.size()+n>MAX_BYTES) throw new java.io.IOException("Too large"); out.write(buffer,0,n); }
        return out.toByteArray();
      }
    } finally { connection.disconnect(); }
  }
  void navigate() { epoch++; finishChooser(null); discardCamera(); pendingSave=null; busy=false; }
  void close() { navigate(); closed=true; worker.shutdownNow(); }
  // Compatibility for already-installed Carrot Web: its QR image decoder and confirmation remain in charge.
  static final String QR_ADAPTER = "(() => { if(window.__carrotNativeFiles) return; window.__carrotNativeFiles=true;"
    + "const update=()=>{const b=document.getElementById('toolsQrCameraBtn');if(!b)return;"
    + "b.disabled=false;b.classList.remove('is-disabled');const label="
    + "(document.documentElement.lang||navigator.language).startsWith('ko')?'카메라 촬영':'Take photo';if(b.textContent!==label)b.textContent=label;b.removeAttribute('title');b.removeAttribute('aria-label');};"
    + "new MutationObserver(update).observe(document.body,{childList:true,subtree:true});"
    + "document.addEventListener('click',e=>{const b=e.target.closest&&e.target.closest('#toolsQrCameraBtn');if(!b)return;"
    + "const i=document.getElementById('toolsQrImageInput');if(!i)return;e.preventDefault();e.stopImmediatePropagation();"
    + "i.setAttribute('capture','environment');i.click();i.removeAttribute('capture');},true);update();})()";
  void pageReady() { if (trusted()) web.evaluateJavascript(QR_ADAPTER,null); }
}
