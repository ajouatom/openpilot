"use strict";
(() => {
  const $ = (id) => document.getElementById(id);
  const ko = (localStorage.getItem("language") || navigator.language || "ko").startsWith("ko");
  const tr = (k, e) => ko ? k : e;
  $("title").textContent = tr("Carrot 내비게이션", "Carrot Navigation");
  $("searchTitle").textContent = tr("목적지 검색", "Find a destination");
  $("search").textContent = tr("검색", "Search");
  $("clear").textContent = tr("Mapbox 목적지 취소", "Clear Mapbox destination");
  $("billingTitle").textContent = tr("Mapbox 요금 발생 주의", "Mapbox usage may incur charges");
  $("billingUsage").textContent = tr("이 화면의 목적지 검색·경로 계산·지도 표시는 Mapbox API를 사용합니다. 계정 요금제와 무료 한도에 따라 사용료가 청구될 수 있습니다. 사용 전 요금과 사용량을 확인하세요.", "Destination search, route calculation and map display on this page use Mapbox APIs. Charges may apply depending on your account plan and free limits. Check pricing and account usage before use.");
  $("billingExternal").textContent = tr("외부 내비의 안내·경로 수신 자체는 Mapbox 검색을 사용하지 않습니다. 다만 Mapbox 키로 배경 지도를 표시하면 지도 사용량이 발생할 수 있습니다.", "Receiving guidance and routes from external navigation does not use Mapbox search. Displaying a background map with a Mapbox key can still generate Mapbox map usage.");
  $("billingPricing").textContent = tr("Mapbox 요금 확인 ↗", "View Mapbox pricing ↗");
  $("note").textContent = tr("키 등록 후 목적지를 검색하고 선택하세요. 선택한 위치는 현재 주행 세션에만 사용되며, 주행이 끝나거나 장치가 재시작되면 지워집니다. 경로 지도는 주행 화면이 켜져 있고 현재 위치와 안내 경로가 있을 때 표시됩니다. 외부 내비 안내가 우선이며, 연결이 끝나면 현재 주행의 Mapbox 목적지를 사용합니다.", "After saving your Public key, search for and select a destination. The selected place is used only for the current drive and is cleared when the drive ends or the device restarts. The route map needs the driving screen, a current position and route guidance. External navigation takes priority; the current drive's Mapbox destination resumes after it disconnects.");
  async function api(path, options) {
    const response = await fetch(`/api/navigation/${path}`, {...options, cache:"no-store"});
    const value = await response.json();
    if (!response.ok) throw new Error(value.error || `HTTP ${response.status}`);
    return value;
  }
  function current(value) { $("current").textContent = value.destination?.place_name || tr("현재 목적지 없음", "No current destination"); }
  $("form").addEventListener("submit", async (event) => {
    event.preventDefault(); $("search").disabled = true; $("results").replaceChildren();
    $("status").textContent = tr("검색 중…", "Searching…");
    try {
      const value = await api(`search?q=${encodeURIComponent($("query").value.trim())}`);
      for (const place of value.results) {
        const row = document.createElement("li"), button = document.createElement("button");
        button.textContent = place.place_name;
        button.addEventListener("click", async () => {
          button.disabled = true;
          try { current(await api("destination", {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(place)}));
            $("status").textContent = tr("현재 주행 목적지로 설정했습니다. GPS와 지도 수신을 기다립니다.", "Destination set for this drive. Waiting for GPS and map data.");
          } catch (error) { $("status").textContent = error.message; }
          finally { button.disabled = false; }
        }); row.append(button); $("results").append(row);
      }
      $("status").textContent = value.results.length ? tr("목적지를 선택하세요.", "Select a destination.") : tr("검색 결과 없음", "No results.");
    } catch (error) { $("status").textContent = error.message; }
    finally { $("search").disabled = false; }
  });
  $("clear").addEventListener("click", async () => { try { current(await api("destination", {method:"DELETE"})); $("status").textContent = ""; } catch (error) { $("status").textContent = error.message; } });
  api("destination").then(current).catch((error) => { $("status").textContent = error.message; });
  let imageUrl;
  const follow = globalThis.CarrotMapFollow?.create($("map"),
    () => waiting(tr("현재 위치를 다시 확인합니다.", "Checking position.")));
  let generation = 0;
  function waiting(message) {
    follow?.clear();
    $("map").hidden = true; $("map").removeAttribute("src");
    if (imageUrl) URL.revokeObjectURL(imageUrl); imageUrl = undefined;
    $("mapStatus").hidden = false; $("mapStatus").textContent = message;
  }
  waiting(tr("현재 위치와 목적지를 확인하고 있습니다.", "Checking position and destination."));
  async function refresh() {
    const current = generation;
    if (!document.hidden) {
      try {
        const started = follow ? performance.now() : 0;
        const response = await fetch(follow?.url() || "/api/navigation/map.png", {cache:"no-store"});
        if (current !== generation) return;
        if (response.status !== 200 && response.status !== 204) throw new Error("waiting");
        const reasons = {
          route_recalculating: tr("경로 계산 중", "Recalculating route"),
          ready: tr("Nav 모델 지도 · 실시간 경로", "Nav model map · Live route"),
          tiles: tr("지도 데이터를 받지 못했습니다. Mapbox 키와 네트워크를 확인하세요.", "Map data unavailable. Check your Mapbox key and network."),
          route: tr("아래에서 목적지를 검색·선택하거나 외부 네비의 안내를 시작하세요. 키 등록만으로는 경로 지도가 표시되지 않습니다.", "Search for and select a destination below, or start external navigation guidance. Saving keys alone does not display a route map."),
          offroad: tr("차량의 주행 화면이 켜지면 경로 지도를 표시합니다. 먼저 아래에서 목적지를 선택하세요.", "The route map is available when the vehicle's driving screen is active. Select a destination below first."),
          waiting: tr("지도 서비스를 기다리는 중입니다. 목적지와 현재 위치를 확인하세요.", "Waiting for the map service. Check your destination and current position."),
          position: tr("현재 GPS 위치를 기다리는 중입니다.", "Waiting for a current GPS position."),
          instruction: tr("현재 경로의 안내를 기다리는 중입니다.", "Waiting for current route instructions."),
          route_position: tr("현재 위치가 안내 경로에서 벗어나 있습니다.", "Current position is away from the route."),
          route_match: tr("순정 내비 안내에 맞는 주변 도로를 확인하고 있습니다.", "Matching stock navigation guidance to nearby map roads."),
          slow: tr("지도 로딩 중입니다. 잠시 기다려 주세요.", "Loading map data. Please wait."),
        };
        const reason = response.headers.get("X-Nav-Map-Status");
        if (response.status === 200 && reason === "ready" && follow &&
            response.headers.get("Content-Type")?.includes("application/json")) {
          if (await follow.show(await response.json(), started, () => current === generation)) {
            $("map").hidden = $("mapStatus").hidden = true;
            if (imageUrl) URL.revokeObjectURL(imageUrl);
            imageUrl = undefined;
          }
        } else if (response.status === 200 && reason === "ready") {
          const next = URL.createObjectURL(await response.blob());
          if (current !== generation) { URL.revokeObjectURL(next); return; }
          follow?.clear();
          $("map").src = next; if (imageUrl) URL.revokeObjectURL(imageUrl); imageUrl = next;
          $("map").hidden = false; $("mapStatus").hidden = true;
        } else if (!(reason === "route_match" && follow?.roadsOnly())) {
          waiting(reasons[reason] || reasons.waiting);
        }
      } catch (_) { if (current === generation) waiting(tr("지도 상태를 받지 못했습니다. 차량과의 연결을 확인하세요.", "Unable to read map status. Check your connection to the vehicle.")); }
    }
    if (current !== generation) return;
    timer = setTimeout(refresh, follow?.active() ? 160 : 500);
  }
  let timer;
  document.addEventListener?.("visibilitychange", () => {
    generation++;
    clearTimeout(timer);
    waiting(tr("현재 위치를 다시 확인합니다.", "Checking position."));
    if (!document.hidden) refresh();
  });
  refresh();
})();
