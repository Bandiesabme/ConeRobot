/* ==========================================================================
   ConeRobot Fleet Dashboard - Module 1: Shared State & Debug Logger
   ========================================================================== */

let map = null;
let robotMarkers = {};
let selectedRobotId = null;
let activeWebSockets = {}; // { 1: WebSocket }
let reconnectTimers = {};  // { 1: timerId }
let realTelemetry = {};    // { 1: { ... } }
let hasAutoCentered = false;

// 2D LiDAR Point Cloud Radar View State (Hidden by default to save CPU)
let lidarRadarOpen = false;
let lidarRadarMaxRangeM = 4.0; // Default zoom radius in meters (1m, 2m, 4m, 8m, 12m)

// Collapsible Modal Telemetry Flaps (Wi-Fi starts collapsed; GNSS SNR starts open)
let snrPanelOpen = true;
let wifiPanelOpen = false;
let wifiAbBaselines = {}; // { [robotId]: { iface, is_usb, avg_rssi, avg_ping, loss_pct, ts } }

let configuredTopics = {
  scan: '/scan',
  odom: '/odom',
  gps_fix: '/fix',
  gps_status: '/gps/status',
  heading: '/imu/heading',
  imu_data: '/imu/data',
  step_status: '/step_status',
  battery: '/battery_state'
};

function createEmptyRobotTelemetry(id) {
  return {
    id: id,
    ip: '',
    online: false,
    lidar: {
      present: false,
      freq_hz: 0,
      sample_count: 0,
      min_dist: null,
      min_angle_deg: null,
      last_scan_time: 0,
      points: [], // Array of [x_forward_m, y_left_m, dist_m] populated when radar is open
      odom_present: false,
      odom_x: null,
      odom_y: null,
      odom_vx: null
    },
    gps: {
      present: false,
      mode: 'NO FIX',
      lat: null,
      lon: null,
      alt: null,
      sats: 0,
      hdop: null,
      diff_age: null,
      avg_snr: null,
      avg_snr_count: null,
      avg_snr_mode: null,
      top16_snr: null,
      top16_count: 0,
      strong_signals: 0,
      total_signals: 0,
      snr_sats: []
    },
    imu: {
      heading: null,
      raw_heading: null,
      enu_offset_deg: 0.0,
      calibrated: false,
      cog_locked: false,
      cog_anchor_lat: null,
      cog_anchor_lon: null,
      cog_anchor_raw_hdg: null,
      pitch: null,
      roll: null,
      yaw: null,
      last_heading_topic_time: 0
    },
    motion: { state: 'Offline', step_progress: '--' },
    health: { cpu_temp: '--', cpu_load: '--', cpu_percent: '--', ram_mb: '--', battery_v: '--', battery_current_a: null, battery_power_w: null, battery_power_str: '--' },
    wifi: {
      present: false,
      iface: null,
      driver: null,
      is_usb: null,
      rssi_dbm: null,
      quality_pct: null,
      retries: null,
      rx_drop: null,
      tx_drop: null,
      last_update: 0,
      ping_ms: null,
      ping_avg_ms: null,
      ping_jitter_ms: null,
      ping_loss_pct: null,
      ping_samples: [],
      rssi_history: [],
      burst_result: null
    }
  };
}

function resetRobotGps(id) {
  if (!realTelemetry[id]) return;
  realTelemetry[id].gps = {
    present: false,
    mode: 'NO FIX',
    lat: null,
    lon: null,
    alt: null,
    sats: 0,
    hdop: null,
    diff_age: null,
    avg_snr: null,
    avg_snr_count: null,
    avg_snr_mode: null,
    top16_snr: null,
    top16_count: 0,
    strong_signals: 0,
    total_signals: 0,
    snr_sats: []
  };
}

function resetRobotLidar(id) {
  if (!realTelemetry[id]) return;
  realTelemetry[id].lidar = {
    present: false,
    freq_hz: 0,
    sample_count: 0,
    min_dist: null,
    min_angle_deg: null,
    last_scan_time: 0,
    points: [],
    odom_present: false,
    odom_x: null,
    odom_y: null,
    odom_vx: null
  };
}

function resetRobotSensors(id) {
  resetRobotGps(id);
  resetRobotLidar(id);
  if (realTelemetry[id]) {
    realTelemetry[id].imu = {
      heading: null,
      raw_heading: null,
      enu_offset_deg: 0.0,
      calibrated: false,
      cog_locked: false,
      cog_anchor_lat: null,
      cog_anchor_lon: null,
      cog_anchor_raw_hdg: null,
      pitch: null,
      roll: null,
      yaw: null,
      last_heading_topic_time: 0
    };
    realTelemetry[id].motion = { state: 'Offline', step_progress: '--' };
    if (realTelemetry[id].wifi) {
      // Preserve rssi_history & ping_samples across short failover reconnects (wlusb0 <-> wlan0)
      realTelemetry[id].wifi.present = false;
      realTelemetry[id].wifi.ping_ms = null;
    }
  }
}

function logDebug(msg, level = 'info') {
  const container = document.getElementById('debug-log-container');
  if (!container) return;
  const timeStr = new Date().toLocaleTimeString();
  let color = '#94a3b8';
  if (level === 'success') color = '#34d399';
  if (level === 'warn') color = '#f59e0b';
  if (level === 'error') color = '#f87171';
  if (level === 'topic') color = '#38bdf8';

  const line = document.createElement('div');
  line.style.color = color;
  line.innerHTML = `<span style="color: #64748b;">[${timeStr}]</span> ${msg}`;
  container.appendChild(line);

  while (container.children.length > 60) {
    container.removeChild(container.firstChild);
  }
  container.scrollTop = container.scrollHeight;
}

// Dynamic Base Station Link Manager (works across Fleet Dashboard and Waypoint Planner)
function updateBaseStationLink(bs) {
  const btn = document.getElementById('btn-base-station');
  const dot = document.getElementById('base-status-dot');
  if (!btn) return;

  if (bs && bs.online) {
    const url = bs.url || (bs.ip ? `http://${bs.ip}:${bs.port || 8080}` : 'http://conerobotbasestation.local:8080');
    btn.href = url;
    btn.title = `Open RTK Base Station Live Dashboard (${bs.ip || bs.host || 'Online'})`;
    btn.setAttribute('data-online', 'true');
    if (dot) {
      dot.className = 'stat-dot green';
    }
  } else {
    btn.href = 'goto_base.html';
    btn.title = 'RTK Base Station offline or searching... Click to open default (conerobotBaseStation.local:8080)';
    btn.setAttribute('data-online', 'false');
    if (dot) {
      dot.className = 'stat-dot red';
    }
  }
}

// Initial probe for Base Station endpoint on load
if (typeof window !== 'undefined') {
  window.addEventListener('DOMContentLoaded', () => {
    fetch('/api/base_station')
      .then(r => r.json())
      .then(bs => updateBaseStationLink(bs))
      .catch(() => {});
  });
}
