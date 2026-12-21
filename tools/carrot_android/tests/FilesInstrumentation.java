package me.shind0.carrotweb;

import android.app.Activity;
import android.app.Instrumentation;
import android.content.ContentValues;
import android.content.Intent;
import android.net.Uri;
import android.os.Bundle;
import android.provider.MediaStore;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import java.io.*;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import org.json.JSONObject;

/** Real Android WebView file reads/downloads; system picker/camera results use disposable fixtures. */
public final class FilesInstrumentation extends Instrumentation {
  private int checks, opened, saved, captures, chooserCalls;
  private Activity screen;
  private WebView web;
  private WebFiles files;
  private Uri input, output;
  private final List<Uri> media=new ArrayList<>();
  private String origin, html;
  private byte[] qr;
  private volatile boolean cancel;
  private String upgrade="";
  private final byte[] json="{\"CruiseMaxVals0\":120}".getBytes(StandardCharsets.UTF_8);
  private void check(boolean value,String reason) { checks++; if(!value)throw new AssertionError(reason+" (#"+checks+")"); }
  @Override public void onCreate(Bundle arguments) { super.onCreate(arguments); if(arguments!=null)upgrade=arguments.getString("upgrade","");start(); }
  private void set(String name,Object value) throws Exception { Field f=MainActivity.class.getDeclaredField(name); f.setAccessible(true); f.set(screen,value); }
  private String js(String script) throws Exception {
    CountDownLatch done=new CountDownLatch(1); String[] result={null};
    runOnMainSync(()->web.evaluateJavascript(script,s->{result[0]=s;done.countDown();}));
    check(done.await(10,TimeUnit.SECONDS),"JavaScript timeout"); return result[0];
  }
  private void waitJs(String expression) throws Exception {
    long end=System.currentTimeMillis()+10000;
    while(System.currentTimeMillis()<end) { if("true".equals(js(expression)))return; Thread.sleep(100); }
    String[] nativeUrl={null};runOnMainSync(()->nativeUrl[0]=web.getUrl());
    throw new AssertionError("JavaScript condition: "+expression+" opened="+opened+" chooser="+chooserCalls+" native="+nativeUrl[0]+" captures="+captures+" result="+js("JSON.stringify({result:window.result,error:window.error,click:window.lastClick,files:document.getElementById('file').files.length,href:location.href})"));
  }
  private void tap(String id) throws Exception {
    org.json.JSONArray point=new org.json.JSONArray(js("(()=>{const r=document.getElementById("+JSONObject.quote(id)+").getBoundingClientRect();return [r.left+r.width/2,r.top+r.height/2,innerWidth]})()"));
    float scale=web.getWidth()/(float)point.getDouble(2);
    float x=(float)point.getDouble(0)*scale,y=(float)point.getDouble(1)*scale;
    long now=android.os.SystemClock.uptimeMillis();
    runOnMainSync(()->web.dispatchTouchEvent(android.view.MotionEvent.obtain(now,now,android.view.MotionEvent.ACTION_DOWN,x,y,0)));
    runOnMainSync(()->web.dispatchTouchEvent(android.view.MotionEvent.obtain(now,now+80,android.view.MotionEvent.ACTION_UP,x,y,0)));
  }
  private Uri document(String name,byte[] bytes) throws Exception {
    ContentValues values=new ContentValues(); values.put(MediaStore.MediaColumns.DISPLAY_NAME,name);
    values.put(MediaStore.MediaColumns.MIME_TYPE,name.endsWith("png")?"image/png":"application/json");
    Uri uri=getTargetContext().getContentResolver().insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI,values); media.add(uri);
    try(OutputStream out=getTargetContext().getContentResolver().openOutputStream(uri)){out.write(bytes);} return uri;
  }
  private byte[] read(Uri uri) throws Exception {
    try(InputStream in=getTargetContext().getContentResolver().openInputStream(uri);ByteArrayOutputStream out=new ByteArrayOutputStream()) {
      byte[] buf=new byte[8192];int n;while((n=in.read(buf))!=-1)out.write(buf,0,n);return out.toByteArray();
    }
  }
  private void waitSaved(byte[] expected) throws Exception {
    long end=System.currentTimeMillis()+10000;
    while(System.currentTimeMillis()<end) { if(output!=null && Arrays.equals(expected,read(output))) { checks++; return; } Thread.sleep(100); }
    throw new AssertionError("Saved bytes differ");
  }
  private void load() throws Exception {
    CountDownLatch done=new CountDownLatch(1);
    runOnMainSync(()->{
      files.navigate();
      web.setWebViewClient(new WebViewClient(){
        public void onPageStarted(WebView view,String url,android.graphics.Bitmap icon){files.navigate();}
        public void onPageFinished(WebView view,String url){files.pageReady();done.countDown();}
        public boolean shouldOverrideUrlLoading(WebView view,android.webkit.WebResourceRequest request){
          if("data".equals(request.getUrl().getScheme())){files.download(request.getUrl().toString(),null);return true;}return false;
        }
      });
      web.loadUrl(origin+"/page");
    });
    check(done.await(10,TimeUnit.SECONDS),"Page load");waitJs("!!document.getElementById('file')");
  }
  @Override public void onStart() {
    Bundle report=new Bundle(); ServerSocket server=null;
    try {
      if (!upgrade.isEmpty()) {
        boolean seed="seed".equals(upgrade);
        android.content.SharedPreferences prefs=getTargetContext().getSharedPreferences("upgrade-test",0);
        if(seed)prefs.edit().putString("marker","carrot-upgrade-preserved").commit();
        else check("carrot-upgrade-preserved".equals(prefs.getString("marker","")),"Native settings preserved through upgrade");
        ConnectionRecovery recovery=new ConnectionRecovery(getTargetContext());
        Method storage=ConnectionRecovery.class.getDeclaredMethod("storage",String.class,JSONObject.class);storage.setAccessible(true);
        JSONObject data=(JSONObject)storage.invoke(recovery,"http://192.168.99.99:7000",seed?new JSONObject().put(ConnectionRecovery.SESSION,"upgrade-fixture-session"):null);
        check("upgrade-fixture-session".equals(data.optString(ConnectionRecovery.SESSION)),
          seed ? "WebView marker written" : "WebView connection storage preserved through upgrade");
        // Chromium batches localStorage disk writes. Do not kill the seeding process
        // until the disposable origin is visible on disk.
        if (seed) {
          File root=new File(getTargetContext().getApplicationInfo().dataDir,"app_webview");
          long deadline=android.os.SystemClock.elapsedRealtime()+10000;
          while (!LegacyOriginHints.read(root).contains("http://192.168.99.99:7000")
              && android.os.SystemClock.elapsedRealtime()<deadline) Thread.sleep(100);
          check(LegacyOriginHints.read(root).contains("http://192.168.99.99:7000"),"WebView marker persisted");
        }
        runOnMainSync(recovery::cancel);
        report.putString("stream","Upgrade storage "+upgrade+" passed\n");finish(Activity.RESULT_OK,report);return;
      }
      java.util.Locale.setDefault(java.util.Locale.ENGLISH);
      getTargetContext().getSharedPreferences("carrot-web",0).edit().putBoolean("voice_auto_start",false).putBoolean("voice_local_first",false).commit();
      server=new ServerSocket(0,8,java.net.InetAddress.getByName("127.0.0.1")); origin="http://127.0.0.1:"+server.getLocalPort();
      final ServerSocket serving=server;
      new Thread(()->{while(!serving.isClosed())try(Socket socket=serving.accept()) {
        BufferedReader reader=new BufferedReader(new InputStreamReader(socket.getInputStream()));String request=reader.readLine(),line;
        while((line=reader.readLine())!=null&&!line.isEmpty()){}
        boolean redirect=request!=null&&request.contains("/redirect");
        boolean page=request!=null&&request.contains("/page ");
        byte[] body=page?html.getBytes(StandardCharsets.UTF_8):json;
        String headers=redirect?"HTTP/1.1 302 Found\r\nLocation: http://example.invalid/secret\r\nContent-Length: 0\r\n\r\n":
          "HTTP/1.1 200 OK\r\nContent-Type: "+(page?"text/html; charset=utf-8":"application/json\r\nContent-Disposition: attachment; filename=params_backup.json")+"\r\nContent-Length: "+body.length+"\r\nConnection: close\r\n\r\n";
        socket.getOutputStream().write(headers.getBytes(StandardCharsets.UTF_8));if(!redirect)socket.getOutputStream().write(body);
      }catch(Exception ignored){}},"fixture-http").start();
      screen=startActivitySync(new Intent(getTargetContext(),MainActivity.class).addFlags(Intent.FLAG_ACTIVITY_NEW_TASK));
      runOnMainSync(()->{try {
        Method stop=MainActivity.class.getDeclaredMethod("stopSearch");stop.setAccessible(true);stop.invoke(screen);
        web=new WebView(screen);web.getSettings().setJavaScriptEnabled(true);web.getSettings().setAllowFileAccess(false);web.getSettings().setAllowContentAccess(false);
        files=new WebFiles(screen,web,u->u.toString().startsWith(origin+"/"));
        web.setWebChromeClient(new android.webkit.WebChromeClient(){
          public boolean onShowFileChooser(WebView v,android.webkit.ValueCallback<Uri[]> c,FileChooserParams p){chooserCalls++;return files.onShowFileChooser(v,c,p);}
        });web.setDownloadListener((u,a,d,m,l)->files.download(u,null));
        set("webFiles",files);set("web",web);screen.setContentView(web);
      }catch(Exception e){throw new RuntimeException(e);}});
      // Use the shipped QR encoder/decoder and a real PNG so capture and gallery exercise image decoding.
      String vendors;
      try(InputStream in=getContext().getAssets().open("vendors.js");ByteArrayOutputStream out=new ByteArrayOutputStream()) {
        byte[] buf=new byte[8192];int n;while((n=in.read(buf))!=-1)out.write(buf,0,n);vendors=out.toString("UTF-8");
      }
      html="<html lang='en'><head><meta name='viewport' content='width=device-width,initial-scale=1'></head><body><input id='file' type='file'><button id='toolsQrCameraBtn' disabled>Camera unavailable</button>"
        +"<input id='toolsQrImageInput' type='file' accept='image/*'><a id='save'>save</a><script>"+vendors
        +";window.result='';document.addEventListener('click',e=>window.lastClick=e.target.id,true);window.onunhandledrejection=e=>window.error=String(e.reason);window.onerror=e=>window.error=String(e);document.getElementById('file').onchange=async e=>{window.result=await e.target.files[0].text();};"
        +"document.getElementById('toolsQrImageInput').onchange=async e=>{const f=e.target.files[0];if(!f)return;const b=await createImageBitmap(f);"
        +"const c=document.createElement('canvas');c.width=b.width;c.height=b.height;const x=c.getContext('2d');x.drawImage(b,0,0);"
        +"const p=x.getImageData(0,0,c.width,c.height);const q=jsQR(p.data,c.width,c.height);window.result=q?q.data:'decode failed';};"
        +"const q=qrcode(0,'L');q.addData('Carrot QR fixture 120');q.make();const c=document.createElement('canvas');"
        +"c.width=c.height=(q.getModuleCount()+8)*8;const x=c.getContext('2d');x.fillStyle='white';x.fillRect(0,0,c.width,c.height);x.fillStyle='black';"
        +"for(let r=0;r<q.getModuleCount();r++)for(let k=0;k<q.getModuleCount();k++)if(q.isDark(r,k))x.fillRect((k+4)*8,(r+4)*8,8,8);"
        +"window.png=c.toDataURL('image/png');</script></body></html>";
      load();qr=WebFiles.png(new org.json.JSONArray("["+js("window.png")+"]").getString(0));
      input=document("carrot-test-input.json",json);output=document("carrot-test-output.json",new byte[0]);
      ActivityMonitor monitor=new ActivityMonitor(){
        @Override public ActivityResult onStartActivity(Intent intent){
          try {
            if(Intent.ACTION_OPEN_DOCUMENT.equals(intent.getAction())) { opened++;return new ActivityResult(cancel?Activity.RESULT_CANCELED:Activity.RESULT_OK,new Intent().setData(input)); }
            if(MediaStore.ACTION_IMAGE_CAPTURE.equals(intent.getAction())) { captures++;Uri dest=intent.getParcelableExtra(MediaStore.EXTRA_OUTPUT);
              try(OutputStream out=getTargetContext().getContentResolver().openOutputStream(dest,"w")){
                android.graphics.Bitmap photo=android.graphics.BitmapFactory.decodeByteArray(qr,0,qr.length);
                photo.compress(android.graphics.Bitmap.CompressFormat.JPEG,92,out);photo.recycle();
              }
              return new ActivityResult(cancel?Activity.RESULT_CANCELED:Activity.RESULT_OK,null);
            }
            if(Intent.ACTION_CREATE_DOCUMENT.equals(intent.getAction())) { saved++;return new ActivityResult(cancel?Activity.RESULT_CANCELED:Activity.RESULT_OK,new Intent().setData(output)); }
          }catch(Exception e){throw new RuntimeException(e);}return null;
        }
      };addMonitor(monitor);
      tap("file");waitJs("window.result==='{\"CruiseMaxVals0\":120}'");check(opened==1,"JSON chooser called");
      input=document("carrot-test-qr.png",qr);js("window.result=''");tap("toolsQrImageInput");waitJs("window.result==='Carrot QR fixture 120'");
      js("window.result=''");tap("toolsQrCameraBtn");waitJs("window.result==='Carrot QR fixture 120'");check(captures==1,"Native camera used");
      cancel=true;js("window.result='untouched'");tap("file");Thread.sleep(300);check("\"untouched\"".equals(js("window.result")),"Picker cancellation does not change page");cancel=false;
      js("const a=document.getElementById('save');a.href=window.png;a.download='test.png'");tap("save");waitSaved(qr);check(saved==1,"PNG download opens saver once");
      output=document("carrot-test-backup.json",new byte[0]);
      js("document.getElementById('save').href="+JSONObject.quote(origin+"/download/params_backup.json"));tap("save");waitSaved(json);check(saved==2,"HTTP attachment opens saver once");
      input=output;js("window.result=''");tap("file");waitJs("window.result==='{\"CruiseMaxVals0\":120}'");
      output=document("carrot-test-cancel.json",new byte[0]);cancel=true;
      runOnMainSync(()->files.download(origin+"/download/params_backup.json",null));
      long cancelDeadline=System.currentTimeMillis()+5000;while(saved<3&&System.currentTimeMillis()<cancelDeadline)Thread.sleep(100);
      Thread.sleep(200);check(saved==3&&read(output).length==0,"Canceled save writes nothing");cancel=false;
      runOnMainSync(()->files.download("http://example.invalid/download/params_backup.json",null));Thread.sleep(200);check(saved==3,"Other device download rejected");
      check(Arrays.equals(json,WebFiles.fetch(origin+"/download/params_backup.json",null)),"HTTP JSON exact bytes");
      try {WebFiles.fetch(origin+"/redirect",null);throw new AssertionError("Redirect followed");}catch(IOException expected){checks++;}
      try {WebFiles.png("data:image/png;base64,aGVsbG8=");throw new AssertionError("Invalid PNG accepted");}catch(IOException expected){checks++;}
      check("carrot-qr.png".equals(WebFiles.safePngName("../bad.png")),"Unsafe filename rejected");
      try {CaptureProvider.file(getTargetContext(),Uri.parse("content://me.shind0.carrotweb.captures/../update.apk"));throw new AssertionError("Path escape accepted");}catch(FileNotFoundException expected){checks++;}
      // Navigation cancels a selected-file callback; a late OS result cannot submit to another page.
      final int[] callbacks={0};runOnMainSync(()->{try {Field f=WebFiles.class.getDeclaredField("chooser");f.setAccessible(true);f.set(files,(android.webkit.ValueCallback<Uri[]>)(u)->{callbacks[0]++;check(u==null,"Navigation returns cancellation");});files.navigate();files.result(WebFiles.PICK,Activity.RESULT_OK,new Intent().setData(input));}catch(Exception e){throw new RuntimeException(e);}});
      check(callbacks[0]==1,"Exactly one cancellation callback");
      removeMonitor(monitor);report.putString("stream","File/QR WebView checks passed: "+checks+"\n");finish(Activity.RESULT_OK,report);
    }catch(Throwable e){report.putString("stream",android.util.Log.getStackTraceString(e));finish(Activity.RESULT_CANCELED,report);}
    finally {try{if(server!=null)server.close();}catch(Exception ignored){}for(Uri u:media)try{getTargetContext().getContentResolver().delete(u,null,null);}catch(Exception ignored){}if(screen!=null)runOnMainSync(()->screen.finish());}
  }
}
