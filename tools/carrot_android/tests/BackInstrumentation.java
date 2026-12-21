package me.shind0.carrotweb;

import android.app.Instrumentation;
import android.content.Intent;
import android.os.Bundle;
import android.os.SystemClock;
import android.webkit.WebView;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;

/** Exercise the system dispatcher and real WebView history, including same-URL menus. */
public final class BackInstrumentation extends Instrumentation {
  private MainActivity screen;
  private WebView web;
  private int checks;
  private volatile int writes;
  private boolean picker;
  @Override public void onCreate(Bundle arguments) {
    super.onCreate(arguments);
    picker=arguments!=null && "yes".equals(arguments.getString("picker"));
    start();
  }
  private void check(boolean value, String message) {
    if (!value) throw new AssertionError(message);
    checks++;
  }
  private void field(String name, Object value) throws Exception {
    Field f=MainActivity.class.getDeclaredField(name); f.setAccessible(true); f.set(screen,value);
  }
  private String js(String script) throws Exception {
    CountDownLatch done=new CountDownLatch(1); String[] result={null};
    runOnMainSync(() -> web.evaluateJavascript(script,value -> {result[0]=value;done.countDown();}));
    if (!done.await(4,TimeUnit.SECONDS)) throw new AssertionError("WebView callback timed out");
    return result[0];
  }
  private void expect(String menu) throws Exception {
    long end=SystemClock.elapsedRealtime()+3500;
    String state="";
    while (SystemClock.elapsedRealtime()<end && !screen.isFinishing() && !screen.isDestroyed()) {
      state=js("document.title");
      if (("\""+menu+"\"").equals(state) && screen.hasWindowFocus()) {checks++;return;}
      SystemClock.sleep(60);
    }
    throw new AssertionError("Expected "+menu+", got "+state+", finishing="+screen.isFinishing()+", focused="+screen.hasWindowFocus());
  }
  private void systemBack() throws Exception { input("input keyevent KEYCODE_BACK"); }
  private void until(String expression) throws Exception {
    long end=SystemClock.elapsedRealtime()+4000;
    while (SystemClock.elapsedRealtime()<end && !screen.isFinishing() && !screen.isDestroyed()) {
      String value=js("window.fixtureError || !!("+expression+")");
      if ("true".equals(value)) { checks++;return; }
      if (!"false".equals(value)) throw new AssertionError(expression+" returned "+value);
      SystemClock.sleep(60);
    }
    throw new AssertionError("Expected "+expression+", finishing="+screen.isFinishing());
  }
  private void dismiss(String open, String selector, String menu) throws Exception {
    js(open);
    until("document.querySelector('"+selector+"')");
    systemBack();
    until("!document.querySelector('"+selector+"')");
    expect(menu);
  }
  private void overlays() throws Exception {
    js("var fixture=document.createElement('script');fixture.src='/back-fixture.js';document.head.append(fixture)");
    until("window.ready");
    dismiss("btnChangeModel.click()", "#modelLibraryDialog[open]", "drive");
    js("menu('tools');btnToolsBluetooth.click()");
    until("document.querySelector('.carrot-bt-dialog[open]')");
    js("confirmInBluetooth()");
    until("!appDialog.hidden && history.state.appDialog");
    systemBack();
    until("appDialog.hidden && window.confirmed===false && document.querySelector('.carrot-bt-dialog[open]')");
    expect("tools");
    systemBack();
    until("!document.querySelector('dialog[open]')");
    expect("tools");
    dismiss("btnToolsObdDiag.click()", ".carrot-obd-dialog[open]", "tools");
    dismiss("openDownload()", ".dashcam-download-dialog[open]", "tools");
    dismiss("document.querySelector('.setting-context__more').click()", ".setting-context__history-dialog[open]", "tools");
    until("document.activeElement.matches('.setting-context__more')");
    dismiss("openBranchPicker()", "#appBranchPicker:not([hidden])", "tools");
    js("openCarPicker();renderCarPickerMakers();appCarPickerList.firstChild.click()");
    until("appCarPickerTitle.textContent==='Demo'");
    systemBack();
    until("!appCarPicker.hidden && appCarPickerTitle.textContent==='Car Select'");
    systemBack();
    until("appCarPicker.hidden");
    dismiss("openDeviceInfoModal('Test','')", ".device-info-modal", "tools");
    js("openTrainingGuide();document.querySelector('[data-training-next]').click()");
    until("!document.querySelector('[data-training-prev]').disabled");
    systemBack();
    until("document.querySelector('[data-training-prev]').disabled");
    systemBack();
    until("!document.querySelector('.training-guide-modal')");
    expect("tools");
    dismiss("showControl('settingFabMenu','#btnSettingSearch')", "#settingFabMenu", "tools");
    dismiss("showControl('pageTools','#btnSysCmdInfo')", "#pageTools", "tools");
    dismiss("showControl('pageTools','.tools-console-dock')", "#pageTools", "tools");
    dismiss("showControl('carrotRtcPerfSummary','#carrotRtcPerfCloseBtn')", "#carrotRtcPerfSummary", "tools");
    dismiss("showControl('carrotReplayControls','#btnCarrotReplayClose')", "#carrotReplayControls", "tools");
    js("btnChangeModel.click();modelLibraryDialog.addEventListener('cancel',e=>e.preventDefault(),{once:true})");
    systemBack();
    until("modelLibraryDialog.open");
    systemBack();
    until("!modelLibraryDialog.open");
    expect("tools");
    systemBack();expect("drive");
    until("writes===0");
    check(writes==0,"No API mutations on Back");
  }
  private void input(String command) throws Exception {
    try (java.io.InputStream stream=new android.os.ParcelFileDescriptor.AutoCloseInputStream(getUiAutomation().executeShellCommand(command))) {
      while (stream.read()!=-1) {}
    }
    waitForIdleSync();
  }
  @Override public void onStart() {
    Bundle result=new Bundle();
    try {
      getTargetContext().getSharedPreferences("carrot-web",0).edit().putBoolean("voice_auto_start",false).commit();
      screen=(MainActivity)startActivitySync(new Intent(getTargetContext(), MainActivity.class).addFlags(Intent.FLAG_ACTIVITY_NEW_TASK));
      runOnMainSync(() -> {
        try {
          Method stop=MainActivity.class.getDeclaredMethod("stopSearch"); stop.setAccessible(true); stop.invoke(screen);
          web=new WebView(screen); web.getSettings().setJavaScriptEnabled(true);
          field("web",web);field("currentAddress","192.168.99.98");field("pageReady",true);
          Field content=MainActivity.class.getDeclaredField("content");content.setAccessible(true);
          android.view.ViewGroup host=(android.view.ViewGroup)content.get(screen);
          host.removeAllViews();host.addView(web,new android.view.ViewGroup.LayoutParams(-1,-1));
          String url="http://192.168.99.98:7000/";
          String html="<title>drive</title><script>"
            +"history.replaceState({page:'carrot',name:'drive'},'');"
            +"function menu(name){history.pushState({page:'setting',name},'');document.title=name}"
            +"onpopstate=e=>document.title=e.state.name;</script><body></body>";
          web.setWebViewClient(new android.webkit.WebViewClient() {
            @Override public android.webkit.WebResourceResponse shouldInterceptRequest(WebView view,android.webkit.WebResourceRequest request) {
              String path=request.getUrl().getPath();
              if (!"GET".equals(request.getMethod())) writes++;
              if (!"/".equals(path)) {
                try {
                  return new android.webkit.WebResourceResponse(path.endsWith(".js")?"application/javascript":"text/html",
                    "UTF-8",getContext().getAssets().open("web"+path));
                } catch (java.io.IOException missing) {
                  return new android.webkit.WebResourceResponse("application/json","UTF-8",new java.io.ByteArrayInputStream(new byte[]{'{','}'}));
                }
              }
              return new android.webkit.WebResourceResponse("text/html","UTF-8",new java.io.ByteArrayInputStream(html.getBytes(java.nio.charset.StandardCharsets.UTF_8)));
            }
          });
          web.loadUrl(url);
        } catch(Exception error) { throw new RuntimeException(error); }
      });
      expect("drive");
      if (picker) {
        runOnMainSync(() -> {
          try { field("returnToPicker",true); } catch (Exception e) { throw new RuntimeException(e); }
        });
        systemBack();
        Field choosing=MainActivity.class.getDeclaredField("choosing");choosing.setAccessible(true);
        Field address=MainActivity.class.getDeclaredField("currentAddress");address.setAccessible(true);
        long until=SystemClock.elapsedRealtime()+3000;
        while(address.get(screen)!=null && SystemClock.elapsedRealtime()<until) SystemClock.sleep(50);
        check(!screen.isFinishing() && choosing.getBoolean(screen) && address.get(screen)==null,
          "Return to the multi-device picker without automatic reconnect");
        systemBack();
        awaitFinish();
        result.putString("stream","Picker Back checks passed\n");finish(-1,result);return;
      }
      overlays();
      js("menu('settings');menu('group');menu('detail');menu('dialog')");
      expect("dialog");
      for(String name:new String[]{"detail","group","settings","drive"}) { systemBack();expect(name); }
      if (android.provider.Settings.Secure.getInt(screen.getContentResolver(),"navigation_mode",0)==2) {
        js("menu('tools');menu('dialog')");
        expect("dialog");
        int y=screen.getResources().getDisplayMetrics().heightPixels/2;
        int x=screen.getResources().getDisplayMetrics().widthPixels/3;
        js("btnChangeModel.click()");
        until("modelLibraryDialog.open");
        input("input swipe 1 "+y+" "+x+" "+y+" 280");
        until("!modelLibraryDialog.open");
        expect("dialog");
        input("input swipe 1 "+y+" "+x+" "+y+" 280");
        expect("tools");
        systemBack();expect("drive");
      }
      js("menu('tools');menu('logs');history.back()");
      expect("tools");
      systemBack();expect("drive");
      js("menu('settings');menu('group')");
      expect("group");
      runOnMainSync(screen::onBackPressed);
      expect("settings");
      systemBack();expect("drive");
      // The first entry must not return to a different device or a staging page.
      runOnMainSync(() -> web.loadUrl("about:blank"));
      expect("");
      runOnMainSync(() -> web.loadUrl("http://192.168.99.98:7000/"));
      expect("drive");
      js("menu('device')");
      expect("device");
      systemBack();expect("drive");
      systemBack();
      awaitFinish();
      result.putString("stream","System Back checks passed: "+checks+"\n");finish(-1,result);
    } catch(Throwable error) {
      result.putString("stream","FAILED: "+android.util.Log.getStackTraceString(error));finish(0,result);
    }
  }
  private void awaitFinish() {
    long end=SystemClock.elapsedRealtime()+3000;
    while(!screen.isFinishing() && SystemClock.elapsedRealtime()<end) SystemClock.sleep(50);
    check(screen.isFinishing(),"Root Back should finish without restarting discovery");
  }
}
