/* ==========================================================================
   ConeRobot Fleet Dashboard - Module 5: Fleet Discovery & Foxglove WebSocket
   ========================================================================== */

// Foxglove Client Publish Channel IDs (Dashboard -> Robot)
const DASHBOARD_CLIENT_CHANNELS = {
  POWER_CMD: 101
};

function encodeStringCDR(channelId, text) {
  const utf8 = new TextEncoder().encode(String(text || ''));
  const strLen = utf8.length + 1; // ROS 2 CDR string length includes null terminator
  // 1B op(1) + 4B channelId + 4B CDR LE header + 4B uint32 length + utf8 bytes + 1B null
  const buf = new ArrayBuffer(14 + utf8.length);
  const view = new DataView(buf);
  view.setUint8(0, 1); // Foxglove Client Publish opcode
  view.setUint32(1, channelId, true);
  // CDR Little-Endian encapsulation header
  view.setUint8(5, 0x00);
  view.setUint8(6, 0x01);
  view.setUint8(7, 0x00);
  view.setUint8(8, 0x00);
  view.setUint32(9, strLen, true);
  const out = new Uint8Array(buf);
  out.set(utf8, 13);
  out[13 + utf8.length] = 0x00;
  return buf;
}

function sendRobotPowerCommand(robotId, command) {
  const ws = activeWebSockets[robotId];
  if (!ws || ws.readyState !== WebSocket.OPEN) {
    logDebug(`⚠️ [Robot ${robotId}] Cannot send '${command}': WebSocket not connected.`, 'warn');
    return false;
  }
  try {
    ws.send(encodeStringCDR(DASHBOARD_CLIENT_CHANNELS.POWER_CMD, command));
    logDebug(`⚡ [Robot ${robotId}] Sent /robot/power_cmd = "${command}"`, 'warn');
    return true;
  } catch (e) {
    logDebug(`❌ [Robot ${robotId}] Failed to send power command: ${e}`, 'error');
    return false;
  }
}

async function startDiscoveryLoop() {
  logDebug('Discovery engine started. Fetching discovered fleet...', 'info');

  async function pollFleet() {
    try {
      const res = await fetch('/api/fleet');
      if (res.ok) {
        const data = await res.json();
        configuredTopics = data.topics || configuredTopics;
        const robots = data.robots || {};

        if (data.base_station && typeof updateBaseStationLink === 'function') {
          updateBaseStationLink(data.base_station);
        }

        for (let i = 1; i <= 13; i++) {
          const rob = robots[i];
          if (rob && rob.online && rob.ip) {
            const prevIp = realTelemetry[i].ip;
            realTelemetry[i].ip = rob.ip;

            const existingWs = activeWebSockets[i];
            const wsIpChanged = Boolean(existingWs && existingWs._robotIp && existingWs._robotIp !== rob.ip);
            const wsStale = Boolean(
              existingWs &&
              existingWs.readyState === WebSocket.OPEN &&
              existingWs._lastMsgTime &&
              (Date.now() - existingWs._lastMsgTime > 12000)
            );

            // Immediately switch WebSocket if the Pi failed over to a new IP (e.g. wlusb0 -> wlan0)
            // or if the previous TCP socket went silently half-open after a USB unplug
            if (wsIpChanged || wsStale) {
              logDebug(`🔄 [Robot ${i}] ${wsIpChanged ? `IP changed (${existingWs._robotIp} → ${rob.ip})` : 'Connection stalled'} — reconnecting immediately...`, 'warn');
              if (reconnectTimers[i]) {
                clearTimeout(reconnectTimers[i]);
                delete reconnectTimers[i];
              }
              try {
                existingWs.onclose = null;
                existingWs.onerror = null;
                existingWs.onmessage = null;
                existingWs.close();
              } catch (e) {}
              delete activeWebSockets[i];
              connectToRobotWebSocket(i, rob.ip, rob.port || 8765);
            } else if (!existingWs && reconnectTimers[i] && prevIp && prevIp !== rob.ip) {
              clearTimeout(reconnectTimers[i]);
              delete reconnectTimers[i];
              connectToRobotWebSocket(i, rob.ip, rob.port || 8765);
            } else if (!existingWs && !reconnectTimers[i]) {
              connectToRobotWebSocket(i, rob.ip, rob.port || 8765);
            }
          } else {
            if (reconnectTimers[i]) {
              clearTimeout(reconnectTimers[i]);
              delete reconnectTimers[i];
            }
            if (activeWebSockets[i]) {
              try { activeWebSockets[i].close(); } catch (e) {}
              delete activeWebSockets[i];
            }
            if (realTelemetry[i]) {
              realTelemetry[i].online = false;
            }
          }
        }
      }
    } catch (e) {}
  }

  await pollFleet();
  setInterval(pollFleet, 5000);
}

function connectToRobotWebSocket(robotId, ip, port) {
  if (activeWebSockets[robotId]) {
    const st = activeWebSockets[robotId].readyState;
    if (st === WebSocket.CONNECTING || st === WebSocket.OPEN) {
      return;
    }
  }

  const wsUrl = `ws://${ip}:${port}`;
  logDebug(`[Robot ${robotId}] Connecting to ${wsUrl}...`, 'info');

  let ws;
  try {
    ws = new WebSocket(wsUrl, ["foxglove.sdk.v1", "foxglove.websocket.v1"]);
  } catch (e) {
    try { ws = new WebSocket(wsUrl); } catch (err) {
      logDebug(`[Robot ${robotId}] WebSocket error: ${err}`, 'error');
      scheduleReconnect(robotId, ip, port);
      return;
    }
  }

  activeWebSockets[robotId] = ws;
  ws._robotIp = ip;
  ws._lastMsgTime = Date.now();
  ws.binaryType = "arraybuffer";

  const subIdToTopic = {};
  const channelIdToTopic = {};
  let subIdCounter = 1;

  ws.onopen = () => {
    logDebug(`🟢 [Robot ${robotId}] Connected to ${wsUrl}!`, 'success');
    ws._lastMsgTime = Date.now();
    realTelemetry[robotId].online = true;

    // Reset sensor telemetry to clean state upon new connection
    if (typeof resetRobotSensors === 'function') {
      resetRobotSensors(robotId);
    }

    try {
      ws.send(JSON.stringify({
        op: "clientInfo",
        name: "ConeRobotFleetDashboard"
      }));
    } catch (e) {}

    // Advertise client publish channel for remote Pi power control (/robot/power_cmd)
    try {
      ws.send(JSON.stringify({
        op: "advertise",
        channels: [
          {
            id: DASHBOARD_CLIENT_CHANNELS.POWER_CMD,
            topic: "/robot/power_cmd",
            encoding: "cdr",
            schemaName: "std_msgs/msg/String"
          }
        ]
      }));
    } catch (e) {}
  };

  ws.onmessage = (event) => {
    ws._lastMsgTime = Date.now();
    realTelemetry[robotId].online = true;

    if (typeof event.data === "string") {
      try {
        const msg = JSON.parse(event.data);

        // 1. Channel Advertisement
        if (msg.op === "advertise" && Array.isArray(msg.channels)) {
          const subscriptions = [];
          let hasLidarTopic = false;
          let hasGpsTopic = false;
          const targetTopics = [
            '/scan',
            '/odom',
            '/fix',
            '/gps/status',
            '/imu/heading',
            '/imu/data',
            '/step_status',
            '/battery_state',
            '/foxglove_bridge/sysinfo',
            '/robot/diagnostics',
            '/robot/system_info'
          ];

          const seen = new Set();
          msg.channels.forEach(ch => {
            const rawTopic = ch.topic || '';
            const topic = rawTopic.startsWith('/') ? rawTopic : '/' + rawTopic;
            const schema = ch.schemaName || '';

            const isScan = topic === configuredTopics.scan || topic === '/scan' || topic.endsWith('/scan');
            const isOdom = topic === configuredTopics.odom || topic === '/odom' || topic.endsWith('/odom') || schema.includes('Odometry');
            const isGpsFix = topic === configuredTopics.gps_fix || topic === '/fix' || topic.endsWith('/fix');
            const isGpsStatus = topic === configuredTopics.gps_status || topic === '/gps/status' || topic.endsWith('/gps/status');
            const isHeading = (topic === configuredTopics.heading || topic === '/imu/heading' || topic.endsWith('/heading')) && !topic.endsWith('/compass_heading');
            const isImuData = topic === configuredTopics.imu_data || topic === '/imu/data' || topic.endsWith('/imu/data');
            const isStep = topic === configuredTopics.step_status || topic === '/step_status' || topic.endsWith('/step_status');
            const isDiag = topic === '/robot/diagnostics' || topic.endsWith('/robot/diagnostics');
            const isSystemInfo = topic === '/robot/system_info' || topic.endsWith('/robot/system_info');
            const isSysinfo = topic === '/foxglove_bridge/sysinfo' || topic.includes('sysinfo');
            const isBattery = topic === configuredTopics.battery ||
                              topic === '/battery_state' ||
                              topic.includes('battery') ||
                              schema.includes('BatteryState');

            if (isScan || isOdom) hasLidarTopic = true;
            if (isGpsFix) hasGpsTopic = true;

            const isTarget = isScan || isOdom || isGpsFix || isGpsStatus || isHeading || isImuData || isStep || isDiag || isSystemInfo || isSysinfo || isBattery || targetTopics.includes(topic) || Object.values(configuredTopics).includes(topic);

            if (isTarget && !seen.has(rawTopic)) {
              seen.add(rawTopic);
              const subId = subIdCounter++;
              subIdToTopic[subId] = rawTopic;
              channelIdToTopic[ch.id] = rawTopic;
              subscriptions.push({
                id: subId,
                channelId: ch.id
              });
            }
          });

          if (hasLidarTopic) {
            realTelemetry[robotId].lidar.present = true;
          } else if (typeof resetRobotLidar === 'function') {
            resetRobotLidar(robotId);
          }

          if (hasGpsTopic) {
            realTelemetry[robotId].gps.present = true;
          } else if (typeof resetRobotGps === 'function') {
            resetRobotGps(robotId);
          }

          const topicNames = subscriptions.map(s => subIdToTopic[s.id]).join(', ');
          logDebug(`🛰️ [Robot ${robotId}] Subscribed to ${subscriptions.length} topics: ${topicNames}`, 'topic');

          if (subscriptions.length > 0) {
            ws.send(JSON.stringify({ op: "subscribe", subscriptions: subscriptions }));
          }
        }
        // 2. Channel Unadvertisement
        else if (msg.op === "unadvertise" && Array.isArray(msg.channelIds)) {
          msg.channelIds.forEach(chId => {
            const rawTopic = channelIdToTopic[chId] || '';
            const topic = rawTopic.startsWith('/') ? rawTopic : '/' + rawTopic;
            if (topic === configuredTopics.gps_fix || topic === '/fix' || topic.endsWith('/fix')) {
              if (typeof resetRobotGps === 'function') resetRobotGps(robotId);
            }
            if (topic === configuredTopics.scan || topic === '/scan' || topic.endsWith('/scan')) {
              if (typeof resetRobotLidar === 'function') resetRobotLidar(robotId);
            }
            delete channelIdToTopic[chId];
          });
        }
        // 3. Message Data
        else if (msg.op === "message" && msg.data) {
          const topic = subIdToTopic[msg.subscriptionId] || channelIdToTopic[msg.channelId] || subIdToTopic[msg.id] || channelIdToTopic[msg.id];
          handleParsedRobotMessage(robotId, topic, msg.data);
        }
      } catch (e) {}
    } else if (event.data instanceof ArrayBuffer) {
      handleBinaryFoxgloveMessage(robotId, event.data, subIdToTopic, channelIdToTopic);
    }
  };

  ws.onerror = () => {};

  ws.onclose = (event) => {
    logDebug(`🔴 [Robot ${robotId}] WebSocket Disconnected (Code: ${event.code}).`, 'warn');
    delete activeWebSockets[robotId];
    if (realTelemetry[robotId]) {
      realTelemetry[robotId].online = false;
      if (typeof resetRobotSensors === 'function') {
        resetRobotSensors(robotId);
      }
    }
    scheduleReconnect(robotId, ip, port);
  };
}

function scheduleReconnect(robotId, ip, port) {
  if (reconnectTimers[robotId]) return;
  if (realTelemetry[robotId] && realTelemetry[robotId].online === false) {
    return;
  }
  reconnectTimers[robotId] = setTimeout(() => {
    delete reconnectTimers[robotId];
    if (realTelemetry[robotId] && realTelemetry[robotId].online !== false) {
      connectToRobotWebSocket(robotId, ip, port);
    }
  }, 4000);
}
