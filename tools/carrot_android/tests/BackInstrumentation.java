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
            +"onpopstate=e=>document.title=e.state.name;</script>";
          web.setWebViewClient(new android.webkit.WebViewClient() {
            @Override public android.webkit.WebResourceResponse shouldInterceptRequest(WebView view,android.webkit.WebResourceRequest request) {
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
      js("menu('settings');menu('group');menu('detail');menu('dialog')");
      expect("dialog");
      for(String name:new String[]{"detail","group","settings","drive"}) { systemBack();expect(name); }
      if (android.provider.Settings.Secure.getInt(screen.getContentResolver(),"navigation_mode",0)==2) {
        js("menu('tools');menu('dialog')");
        expect("dialog");
        int y=screen.getResources().getDisplayMetrics().heightPixels/2;
        int x=screen.getResources().getDisplayMetrics().widthPixels/3;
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
