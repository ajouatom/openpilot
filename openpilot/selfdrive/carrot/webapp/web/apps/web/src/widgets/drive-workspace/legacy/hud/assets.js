"use strict";

// Vite resolves the cluster artwork at build time, including on a static subpath.
// The device page may not load images from data URLs, so small files stay separate.
import CARROT_URI from '@artwork/icons_mici/carrot_wheel_org.png?url';
import LFA_LANE_URI from '@artwork/icons_mici/carrot_wheel_lane.png?url&no-inline';
import WIFI_URI from '@artwork/icons_mici/settings/network/wifi_strength_full.png?url&no-inline';
import TRAFFIC_RED_URI from '@artwork/images/traffic_red.png?url';
import TRAFFIC_GREEN_URI from '@artwork/images/traffic_green.png?url';

export {
  CARROT_URI,
  LFA_LANE_URI,
  TRAFFIC_GREEN_URI,
  TRAFFIC_RED_URI,
  WIFI_URI,
};
