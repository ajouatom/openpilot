package me.shind0.carrotweb;

import java.io.*;
import java.net.*;
import java.net.http.*;
import java.nio.charset.StandardCharsets;
import java.time.Duration;
import java.util.*;
import org.json.JSONObject;

// The test runner inserts the installed app's platform-independent methods at compile time.
// Only the Android storage, lifecycle and network transports are substituted.
final class InstalledApp {
  // @android-methods

  private static void require(boolean condition, String message) {
    if (!condition) throw new AssertionError(message);
  }

  private record Target(DeviceProbe probe, String address) {}
  private static String deviceName(Target target) {
    // @android-name
    return name;
  }

  private static void probe(String base, String address, String mode) throws Exception {
    DeviceProbe request = new DeviceProbe(url -> {
      require(url.getHost().equals(address) && url.getPort() == 7000, "unexpected probe target");
      return (HttpURLConnection) new URL(base + url.getFile()).openConnection();
    });
    try {
      if (mode.equals("discover")) {
        require(request.verify(address), "installed app rejected device");
        require(deviceName(new Target(request, address)).equals("HYUNDAI_SONATA"), "vehicle name");
        byte[] saved = fetch(base + "/download/params_backup.json", null);
        require(saved.length > 2 && Arrays.equals(saved, fetch(base + "/api/v1/system/backup", null)), "backup mismatch");
      }
      JSONObject status = new JSONObject(request.get(address,"/api/tools/git_status",65536));
      require(verifiedUpdate(status) == mode.equals("available"), "unexpected update greeting: " + mode);
    } finally {
      request.close();
    }
  }

  private final HttpClient client = HttpClient.newBuilder().version(HttpClient.Version.HTTP_1_1)
      .connectTimeout(Duration.ofSeconds(3)).build();
  private final Map<String, JSONObject> stores = new HashMap<>();
  private final List<String> calls = new ArrayList<>();
  private String device, relay, previous, next;
  private boolean cancelled;
  private final Object activity = new Object();
  private void remember(Object context, String origin) {}
  private void check() throws InterruptedException {
    if (cancelled) throw new InterruptedException();
  }

  private JSONObject storage(String origin, JSONObject update) throws Exception {
    if (update != null) stores.put(origin, new JSONObject(update.toString()));
    return new JSONObject(stores.get(origin).toString());
  }

  private JSONObject post(String target, String origin, String token, JSONObject body) throws Exception {
    check();
    boolean account = target.startsWith(RELAY + "/bridge/");
    require(account || target.startsWith(next + "/api/"), "unexpected request");
    String path = URI.create(target).getPath();
    calls.add(path);
    HttpRequest.Builder request = HttpRequest.newBuilder(URI.create((account ? relay : device) + path))
        .timeout(Duration.ofSeconds(5)).header("Origin",origin).header("Content-Type","application/json");
    if (account) request.header("Authorization","Bearer " + token);
    else {
      require(token == null, "account credential reached device");
      request.header("Host",URI.create(next).getAuthority());
    }
    HttpResponse<String> response = client.send(request.POST(HttpRequest.BodyPublishers.ofString(body.toString())).build(),
        HttpResponse.BodyHandlers.ofString(StandardCharsets.UTF_8));
    if (response.statusCode() != 200) throw new HttpFailure(response.statusCode());
    require(response.body().getBytes(StandardCharsets.UTF_8).length <= 16384, "response too large");
    if (stopAfterProof && path.endsWith("/proof")) cancelled = true;
    return new JSONObject(response.body());
  }

  private void restore(String base, JSONObject input) throws Exception {
    device = base;
    relay = input.getString("relay");
    require(relay.matches("http://127[.]0[.]0[.]1:[0-9]+"), "expected local relay");
    previous = input.getString("previous");
    next = input.getString("next");
    JSONObject original = input.getJSONObject("saved");
    stores.put(previous, original);
    stores.put(next, new JSONObject());
    List<String> origins = List.of(next,previous);
    String proof = "/api/assistant/connection/proof", move = "/api/assistant/connection/move";

    // Interrupt after the device has verified ownership but before it moves any permission.
    cancelled = false;
    stopAfterProof = true;
    try { recover(next, origins); throw new AssertionError("cancel ignored"); }
    catch (InterruptedException expected) {}
    require(calls.equals(List.of("/bridge/inspect","/bridge/relocate",proof)), "unexpected cancellation order");
    require(stores.get(next).length() == 0, "cancel wrote storage");
    cancelled = false;
    stopAfterProof = false;
    calls.clear();
    require(recover(next, origins).isEmpty(), "address recovery failed");
    require(calls.equals(List.of("/bridge/inspect","/bridge/inspect","/bridge/relocate",proof,move)), "unexpected retry order");
    JSONObject restored = stores.get(next);
    String account = new JSONObject(restored.getString(SESSION)).getString("browser_token");
    require(stores.get(previous).toString().equals(original.toString()), "previous copy changed");
    require("linked".equals(post(next + "/api/v1/assistant/connection", next, null,
        new JSONObject().put("action","inspect").put("browser_token",account)).getString("status")), "account not linked");
    for (String role : ROLES) {
      String credential = restored.getString(key(role));
      require(credential.equals(original.getString(key(role))), "unexpected role");
      require("enabled".equals(post(next + "/api/v1/assistant/" + role,next,null,
          new JSONObject().put("action","inspect").put("token",credential)).getString("status")), "grant lost");
    }
  }

  private boolean stopAfterProof;

  public static void main(String[] args) throws Exception {
    String base = args[0];
    require(base.matches("http://127[.]0[.]0[.]1:[0-9]+"), "expected isolated host");
    if (args[1].equals("restore")) {
      new InstalledApp().restore(base, new JSONObject(new String(System.in.readAllBytes(), StandardCharsets.UTF_8)));
    } else {
      probe(base, args[2], args[1]);
    }
  }
}
