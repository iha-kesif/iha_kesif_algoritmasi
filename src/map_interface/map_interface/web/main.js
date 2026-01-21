/* global L */

// ------------------------
// Helpers
// ------------------------
function getEl(id) {
    return document.getElementById(id);
}

function setText(id, text) {
    const el = getEl(id);
    if (el) el.textContent = text;
}

function setHTML(id, html) {
    const el = getEl(id);
    if (el) el.innerHTML = html;
}

function nowMs() {
    return Date.now();
}

function safeNum(x, fallback = 0) {
    const n = Number(x);
    return Number.isFinite(n) ? n : fallback;
}

// ------------------------
// Map init
// ------------------------
const map = L.map("map").setView([41.027918950811234, 28.884249490322418], 13);

L.tileLayer("https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png", {
    maxZoom: 19,
    attribution: "© OpenStreetMap contributors",
}).addTo(map);

// ------------------------
// State
// ------------------------
let detectionMarkers = {};
let carMarkers = {};
let scannedCarMarkers = {};
let routePolyline = null;
let routeWaypointMarkers = [];
let missionLayer = null;
let droneMarker = null;
let targetMarker = null;
let fovPolygon = null;
let gotoMode = false;

const staleTimeoutMs = 5000;
let lastMessageAt = nowMs();

// WS reconnect control
let ws = null;
let connecting = false;
let reconnectTimer = null;
let lastSendAt = 0;
const minSendIntervalMs = 50;

// ------------------------
// Icons
// ------------------------
function createDroneIcon(headingDeg = 0) {
    const normalized = ((headingDeg % 360) + 360) % 360;
    const html = `
    <div class="drone-icon-wrap" style="transform: rotate(${normalized}deg);">
      <div class="drone-body">
        <div class="drone-arm arm-h"></div>
        <div class="drone-arm arm-v"></div>
        <div class="drone-hub"></div>
        <div class="drone-prop p1"></div>
        <div class="drone-prop p2"></div>
        <div class="drone-prop p3"></div>
        <div class="drone-prop p4"></div>
        <div class="drone-heading"></div>
      </div>
    </div>`;

    return L.divIcon({
        className: "drone-icon",
        html,
        iconSize: [44, 44],
        iconAnchor: [22, 22],
    });
}

const detectionIcon = L.divIcon({
    className: "detection-icon",
    html: '<div class="detection-marker">🎯</div>',
    iconSize: [30, 30],
    iconAnchor: [15, 15],
});

const carIcon = L.divIcon({
    className: "car-icon",
    html: '<div class="car-marker">🚗</div>',
    iconSize: [30, 30],
    iconAnchor: [15, 15],
});

const scannedCarIcon = L.divIcon({
    className: "car-icon scanned",
    html: '<div class="car-marker scanned">✅</div>',
    iconSize: [30, 30],
    iconAnchor: [15, 15],
});

const targetIcon = L.divIcon({
    className: "target-icon",
    html: '<div class="target-marker">📍</div>',
    iconSize: [35, 35],
    iconAnchor: [17, 35],
});

// ------------------------
// Draw controls
// ------------------------
const drawnItems = new L.FeatureGroup();
map.addLayer(drawnItems);

const drawControl = new L.Control.Draw({
    position: "topright",
    draw: {
        polygon: false,
        rectangle: { shapeOptions: { color: "#3498db", fillOpacity: 0.2 } },
        circle: false,
        circlemarker: false,
        marker: false,
        polyline: false,
    },
    edit: { featureGroup: drawnItems, remove: true },
});
map.addControl(drawControl);

// Target plate state
let targetPlate = null;
let pendingMissionCoords = null;
let pendingMissionArea = NaN;
let activeDrawLayer = null;

// Mission draw created -> show modal
map.on(L.Draw.Event.CREATED, function (event) {
    const layer = event.layer;
    activeDrawLayer = null;

    if (missionLayer) drawnItems.removeLayer(missionLayer);
    missionLayer = layer;
    drawnItems.addLayer(layer);

    let coords = [];
    if (layer instanceof L.Polygon || layer instanceof L.Rectangle) {
        const latlngs = layer.getLatLngs()?.[0] || [];
        coords = latlngs.map((ll) => [ll.lat, ll.lng]);
    }

    let area = NaN;
    try {
        if (L.GeometryUtil && layer.getLatLngs && layer.getLatLngs()[0]) {
            area = L.GeometryUtil.geodesicArea(layer.getLatLngs()[0]);
        }
    } catch (_) {
        area = NaN;
    }

    updateMissionInfo(coords, area);

    pendingMissionCoords = coords;
    pendingMissionArea = area;
    showPlateModal(area);
    setLiveAreaText(area);
});

// Live area display during drawing
map.on("draw:drawvertex", updateLiveArea);
map.on("draw:editvertex", updateLiveArea);
map.on("draw:editmove", updateLiveArea);
map.on("draw:drawstart", function (e) {
    activeDrawLayer = e.layer || null;
    setText("liveArea", "Canlı Alan: Çizim yapılıyor...");
});
map.on("draw:drawstop", function () {
    setText("liveArea", "Canlı Alan: -");
    activeDrawLayer = null;
});
map.on(L.Draw.Event.EDITED, function (e) {
    const layers = e.layers ? e.layers.getLayers() : [];
    layers.forEach((layer) => {
        if (layer === missionLayer) {
            const latlngs = layer.getLatLngs()?.[0] || layer.getLatLngs();
            if (latlngs && latlngs.length >= 3) {
                const area = L.GeometryUtil.geodesicArea(latlngs);
                updateMissionInfo(latlngs.map((ll) => [ll.lat, ll.lng]), area);
                setLiveAreaText(area);
            }
        }
    });
});

function setLiveAreaText(area) {
    if (!Number.isFinite(area)) {
        setText("liveArea", "Canlı Alan: -");
        return;
    }
    setText("liveArea", `Canlı Alan: ${area.toFixed(0)} m²`);
}

function computeAreaFromLayer(layer) {
    if (!layer || !layer.getLatLngs || !L.GeometryUtil) return NaN;
    const latlngs = layer.getLatLngs()[0] || layer.getLatLngs();
    if (!latlngs || latlngs.length < 3) return NaN;
    return L.GeometryUtil.geodesicArea(latlngs);
}

function updateLiveArea(e) {
    try {
        if (e.layer) {
            const area = computeAreaFromLayer(e.layer);
            if (Number.isFinite(area)) {
                setLiveAreaText(area);
                return;
            }
        }

        const layers = e.layers ? (e.layers.getLayers ? e.layers.getLayers() : e.layers) : null;
        if (layers) {
            for (const id in layers) {
                const layer = layers[id];
                const area = computeAreaFromLayer(layer);
                if (Number.isFinite(area)) {
                    setLiveAreaText(area);
                    return;
                }
            }
        }

        if (activeDrawLayer) {
            const area = computeAreaFromLayer(activeDrawLayer);
            if (Number.isFinite(area)) {
                setLiveAreaText(area);
                return;
            }
        }
    } catch (_) {
        /* ignore */
    }
}

// Plate modal functions
function showPlateModal(area) {
    const modal = getEl("plateModal");
    const areaInfo = getEl("modalAreaInfo");
    const plateInput = getEl("targetPlateInput");

    if (modal) {
        modal.style.display = "flex";
        if (areaInfo && Number.isFinite(area)) {
            const km2 = (area / 1e6).toFixed(3);
            const m2 = area.toFixed(0);
            areaInfo.textContent = `Alan: ${m2} m² (${km2} km²)`;
        }
        if (plateInput) {
            plateInput.value = "";
            plateInput.focus();
        }
    }
}

function hidePlateModal() {
    const modal = getEl("plateModal");
    if (modal) modal.style.display = "none";
}

function confirmMission() {
    const plateInput = getEl("targetPlateInput");
    const altInput = getEl("missionAltInput");

    let plate = plateInput ? plateInput.value.trim().toUpperCase().replace(/\s/g, "") : "";
    let altitude = altInput ? parseFloat(altInput.value) || 50 : 50;

    if (plate && !isValidTurkishPlate(plate)) {
        alert("Geçersiz plaka formatı!\nÖrnek: 34ABC1234");
        return;
    }

    targetPlate = plate || null;
    updateTargetPlateDisplay();

    if (pendingMissionCoords && pendingMissionCoords.length >= 3) {
        sendMissionAreaWithPlate(pendingMissionCoords, altitude, targetPlate);
    }

    hidePlateModal();
    pendingMissionCoords = null;
}

function cancelMissionModal() {
    hidePlateModal();
    if (missionLayer) {
        drawnItems.removeLayer(missionLayer);
        missionLayer = null;
    }
    pendingMissionCoords = null;
    updateMissionInfo([], NaN);
}

function isValidTurkishPlate(plate) {
    const patterns = [/^[0-9]{2}[A-Z]{1,3}[0-9]{2,4}$/];
    return patterns.some((p) => p.test(plate));
}

function updateTargetPlateDisplay() {
    const display = getEl("targetPlateDisplay");
    const clearBtn = getEl("clearTargetPlateBtn");
    const panel = getEl("targetPlateInfo");

    if (display) {
        if (targetPlate) {
            display.innerHTML = `<strong style="font-size:18px;">🎯 ${targetPlate}</strong><br><small>Bu plaka aranıyor...</small>`;
            if (clearBtn) clearBtn.style.display = "inline-block";
            if (panel) panel.classList.remove("found");
        } else {
            display.textContent = "Hedef plaka seçilmedi";
            if (clearBtn) clearBtn.style.display = "none";
            if (panel) panel.classList.remove("found");
        }
    }
}

function clearTargetPlate() {
    targetPlate = null;
    updateTargetPlateDisplay();
    sendToROS({ type: "command", command: "set_target_plate", plate: null });
}

function sendMissionAreaWithPlate(coords, altitude, plate) {
    sendToROS({
        type: "mission_area",
        coordinates: coords,
        altitude: altitude,
        target_plate: plate,
    });
}

function handleTargetPlateFound(data) {
    const panel = getEl("targetPlateInfo");
    const display = getEl("targetPlateDisplay");
    if (data.plate) {
        targetPlate = data.plate;
    }

    if (panel && display) {
        panel.classList.add("found");
        display.innerHTML = `<strong style="font-size:18px;">✅ BULUNDU: ${data.plate}</strong><br><small>Konum: ${data.lat?.toFixed(6)}, ${data.lon?.toFixed(6)}</small><br><small>Eve dönülüyor...</small>`;
    }

    updateStatus("🎉 Hedef plaka bulundu! RTL başlatılıyor...", "success");
}

// Modal button handlers
const modalConfirmBtn = getEl("modalConfirmBtn");
const modalCancelBtn = getEl("modalCancelBtn");
const clearTargetPlateBtn = getEl("clearTargetPlateBtn");

if (modalConfirmBtn) modalConfirmBtn.addEventListener("click", confirmMission);
if (modalCancelBtn) modalCancelBtn.addEventListener("click", cancelMissionModal);
if (clearTargetPlateBtn) clearTargetPlateBtn.addEventListener("click", clearTargetPlate);

// Enter key in plate input
const plateInput = getEl("targetPlateInput");
if (plateInput) {
    plateInput.addEventListener("keydown", function (e) {
        if (e.key === "Enter") confirmMission();
        if (e.key === "Escape") cancelMissionModal();
    });
}

// Mission delete
map.on(L.Draw.Event.DELETED, function () {
    missionLayer = null;
    updateMissionInfo([], NaN);
    setText("missionArea", "Alan: -");
    targetPlate = null;
    updateTargetPlateDisplay();
    sendMissionArea([]);
});

// Goto click
map.on("click", function (e) {
    if (!gotoMode) return;

    const lat = e.latlng.lat;
    const lon = e.latlng.lng;

    const configInput = prompt(
        "Hedefe Git ayarları (opsiyonel)\nFormat: irtifa,heading (örn: 35,90)\nBoş bırak ya da Enter: varsayılan irtifa/başlık kullanılır",
        ""
    );

    let alt = null;
    let heading = null;

    if (configInput !== null) {
        const parts = configInput.split(",").map((p) => p.trim());
        if (parts[0]) {
            const a = parseFloat(parts[0]);
            if (Number.isFinite(a) && a > 0) alt = a;
        }
        if (parts[1]) {
            const h = parseFloat(parts[1]);
            if (Number.isFinite(h)) heading = ((h % 360) + 360) % 360;
        }
    }

    sendGotoCommand(lat, lon, alt, heading);

    if (targetMarker) {
        targetMarker.setLatLng([lat, lon]);
    } else {
        targetMarker = L.marker([lat, lon], { icon: targetIcon }).addTo(map);
        targetMarker.bindPopup("📍 Hedef Nokta");
    }

    targetMarker.setPopupContent(
        `<b>📍 Hedef Nokta</b><br/>Lat: ${lat.toFixed(6)}<br/>Lon: ${lon.toFixed(6)}`
    );

    toggleGotoMode(false);
});

// ------------------------
// UI helpers
// ------------------------
function updateStatus(message, level = "info") {
    const statusEl = getEl("uavStatus");
    if (!statusEl) return;

    statusEl.textContent = `Durum: ${message}`;
    statusEl.style.backgroundColor =
        level === "success"
            ? "rgba(39, 174, 96, 0.3)"
            : level === "error"
                ? "rgba(231, 76, 60, 0.3)"
                : "rgba(255, 255, 255, 0.1)";
}

function updateMissionInfo(coords, area) {
    const areaEl = getEl("missionArea");
    if (!areaEl) return;

    if (!Number.isFinite(area)) {
        areaEl.textContent = "Alan: -";
        setLiveAreaText(NaN);
    } else {
        const m2 = area.toFixed(0);
        const km2 = (area / 1e6).toFixed(3);
        areaEl.textContent = `Alan: ${m2} m² (${km2} km²)`;
        setLiveAreaText(area);
    }
}

// Drone UI update
function updateDroneUIOnly({ alt, relAlt, groundSpeed, vz, armed, mode, connected }) {
    setText("droneAltitude", `${safeNum(alt).toFixed(1)}m`);
    setText("droneRelAlt", `${safeNum(relAlt).toFixed(1)}m`);
    setText("droneSpeed", `${safeNum(groundSpeed).toFixed(1)} m/s`);
    setText("droneVSpeed", `${safeNum(vz).toFixed(1)} m/s`);
    setText("uavMode", `Mod: ${mode || "-"}`);

    const connEl = getEl("droneConnection");
    const armedEl = getEl("droneArmed");

    if (connEl) {
        if (connected) {
            connEl.textContent = "🟢 Bağlı";
            connEl.style.color = "#27ae60";
        } else {
            connEl.textContent = "🔴 Bağlantı Yok";
            connEl.style.color = "#e74c3c";
        }
    }

    if (armedEl) {
        if (armed) {
            armedEl.textContent = "✅ Armed";
            armedEl.style.color = "#27ae60";
        } else {
            armedEl.textContent = "❌ Disarmed";
            armedEl.style.color = "#e74c3c";
        }
    }
}

// Drone marker update
function updateDroneMarker(lat, lon, popupHtml, headingDeg = 0) {
    if (!Number.isFinite(lat) || !Number.isFinite(lon)) return;
    if (lat === 0 && lon === 0) return;

    const icon = createDroneIcon(headingDeg);

    if (!droneMarker) {
        droneMarker = L.marker([lat, lon], { icon }).addTo(map);
        droneMarker.bindPopup("🚁 Drone");
        map.setView([lat, lon], 16);
    } else {
        droneMarker.setLatLng([lat, lon]);
        droneMarker.setIcon(icon);
    }
    droneMarker.setPopupContent(popupHtml);

    setText("dronePosition", `${lat.toFixed(6)}, ${lon.toFixed(6)}`);
}

function updateDronePosition(lat, lon, alt, armed, mode, connected, relAlt = 0, groundSpeed = 0, vz = 0, headingDeg = 0) {
    lastMessageAt = nowMs();

    updateDroneUIOnly({ alt, relAlt, groundSpeed, vz, armed, mode, connected });

    const alat = safeNum(lat, 0);
    const alon = safeNum(lon, 0);

    const armedStr = armed ? "✅ ARM" : "❌ DISARM";
    const connectedStr = connected ? "🟢 Bağlı" : "🔴 Bağlantı Yok";

    const popup = `
    <b>🚁 Drone</b><br/>
    Konum: ${alat.toFixed(6)}, ${alon.toFixed(6)}<br/>
    Yerden Yükseklik: ${safeNum(relAlt).toFixed(1)}m<br/>
    Yatay Hız: ${safeNum(groundSpeed).toFixed(1)} m/s<br/>
    Dikey Hız: ${safeNum(vz).toFixed(1)} m/s<br/>
    Mod: ${mode || "-"}<br/>
    ${armedStr} | ${connectedStr}
  `;

    updateDroneMarker(alat, alon, popup, headingDeg);

    if (connected) {
        updateStatus(armed ? `${mode} - ARM` : `${mode} - DISARM`, armed ? "success" : "info");
    } else {
        updateStatus("Bağlantı yok", "error");
    }
}

// ------------------------
// FOV polygon
// ------------------------
function updateFOVPolygon(corners, area_m2) {
    if (!corners || corners.length !== 4) return;

    if (fovPolygon) {
        map.removeLayer(fovPolygon);
        fovPolygon = null;
    }

    const latlngs = corners.map((c) => [c[0], c[1]]);

    fovPolygon = L.polygon(latlngs, {
        color: "#00d4ff",
        fillColor: "#000000FF",
        fillOpacity: 0.15,
        weight: 2,
        dashArray: "5, 5",
    }).addTo(map);
}

function clearFOVPolygon() {
    if (!fovPolygon) return;
    map.removeLayer(fovPolygon);
    fovPolygon = null;
}

function applyCameraFOV(cameraFov) {
    if (!cameraFov || !Array.isArray(cameraFov.corners) || cameraFov.corners.length !== 4) {
        clearFOVPolygon();
        return;
    }
    updateFOVPolygon(cameraFov.corners, cameraFov.area_m2);
}

// ------------------------
// Detections
// ------------------------
function clearDetectionMarkers() {
    Object.values(detectionMarkers).forEach((m) => map.removeLayer(m));
    detectionMarkers = {};
}

function clearCarMarkers() {
    Object.values(carMarkers).forEach((m) => map.removeLayer(m));
    carMarkers = {};
    Object.values(scannedCarMarkers).forEach((m) => map.removeLayer(m));
    scannedCarMarkers = {};
}

function addOrUpdateMarker(id, lat, lon, info) {
    const key = String(id);
    if (detectionMarkers[key]) {
        detectionMarkers[key].setLatLng([lat, lon]);
        detectionMarkers[key].bindPopup(info);
    } else {
        const m = L.marker([lat, lon], { icon: detectionIcon }).addTo(map);
        m.bindPopup(info);
        detectionMarkers[key] = m;
    }
}

function handleDetection(data) {
    const lat = safeNum(data.lat, 0);
    const lon = safeNum(data.lon, 0);
    if (!lat || !lon) return;

    const id = data.id || `d_${nowMs()}`;
    const conf = data.confidence ?? data.conf ?? "N/A";
    const info = `<b>🎯 ${id}</b><br/>lat:${lat.toFixed(6)} lon:${lon.toFixed(6)}<br/>conf:${conf}`;
    addOrUpdateMarker(id, lat, lon, info);
}

function handleGeolocatedDetections(payload) {
    if (!payload) return;
    if (payload.reset) clearDetectionMarkers();

    const list = Array.isArray(payload.all_detections)
        ? payload.all_detections
        : Array.isArray(payload.detections)
            ? payload.detections
            : [];
    if (!list.length) return;

    const ts = payload.timestamp || nowMs();
    list.forEach((det, idx) => {
        const lat = safeNum(det.lat, 0);
        const lon = safeNum(det.lon, 0);
        if (!lat || !lon) return;

        const clsName = det.cls_name || `cls_${det.cls_id ?? "?"}`;
        const confVal = det.conf !== undefined ? Number(det.conf).toFixed(2) : null;
        const infoLines = [`<b>🎯 ${clsName}</b>`, `lat:${lat.toFixed(6)} lon:${lon.toFixed(6)}`];
        if (confVal !== null) infoLines.push(`conf:${confVal}`);
        if (det.text) infoLines.push(`plate:${det.text}`);
        const info = infoLines.join("<br/>");
        const key = det.id || det.key || `${lat.toFixed(6)}_${lon.toFixed(6)}_${clsName}_${idx}_${ts}`;
        addOrUpdateMarker(key, lat, lon, info);
    });
}

function handleCarDetections(payload) {
    if (!payload) return;
    const pending = Array.isArray(payload.cars) ? payload.cars : [];
    const scanned = Array.isArray(payload.scanned) ? payload.scanned : [];

    clearCarMarkers();
    Object.values(scannedCarMarkers).forEach((m) => map.removeLayer(m));
    scannedCarMarkers = {};

    pending.forEach((car, idx) => {
        const lat = safeNum(car.lat, 0);
        const lon = safeNum(car.lon, 0);
        if (!lat || !lon) return;
        const clsName = car.cls_name || "car";
        const confVal = car.conf !== undefined ? Number(car.conf).toFixed(2) : null;
        const infoLines = [`<b>🚗 ${clsName}</b>`, `lat:${lat.toFixed(6)} lon:${lon.toFixed(6)}`];
        if (confVal !== null) infoLines.push(`conf:${confVal}`);
        if (car.text) infoLines.push(`plate:${car.text}`);
        const info = infoLines.join("<br/>");
        const key = car.id || `pending_${lat.toFixed(6)}_${lon.toFixed(6)}_${idx}`;
        const m = L.marker([lat, lon], { icon: carIcon }).addTo(map);
        m.bindPopup(info);
        carMarkers[key] = m;
    });

    scanned.forEach((car, idx) => {
        const lat = safeNum(car.lat, 0);
        const lon = safeNum(car.lon, 0);
        if (!lat || !lon) return;
        const clsName = car.cls_name || "car";
        const confVal = car.conf !== undefined ? Number(car.conf).toFixed(2) : null;
        const infoLines = [`<b>✅ ${clsName}</b>`, `lat:${lat.toFixed(6)} lon:${lon.toFixed(6)}`];
        if (confVal !== null) infoLines.push(`conf:${confVal}`);
        if (car.text) infoLines.push(`plate:${car.text}`);
        const info = infoLines.join("<br/>");
        const key = car.id || `scanned_${lat.toFixed(6)}_${lon.toFixed(6)}_${idx}`;
        const m = L.marker([lat, lon], { icon: scannedCarIcon }).addTo(map);
        m.bindPopup(info);
        scannedCarMarkers[key] = m;
    });
}

// ------------------------
// Route visualization
// ------------------------
function clearRouteLayers() {
    if (routePolyline) {
        map.removeLayer(routePolyline);
        routePolyline = null;
    }
    routeWaypointMarkers.forEach((m) => map.removeLayer(m));
    routeWaypointMarkers = [];
}

function createWaypointIcon(index, isActive = false) {
    const html = `<div class="route-waypoint ${isActive ? "active" : ""}"><span>${index}</span></div>`;
    return L.divIcon({
        className: "route-waypoint-icon",
        html,
        iconSize: [28, 28],
        iconAnchor: [14, 14],
    });
}

function renderRouteState(route) {
    clearRouteLayers();

    const wps = Array.isArray(route?.waypoints) ? route.waypoints : [];
    if (!wps.length) return;

    const visitedFlags = wps.map((wp, idx) => {
        if (wp.is_visited) return true;
        if (Number.isFinite(route?.current_index)) {
            return idx < Number(route.current_index);
        }
        return false;
    });

    const activeWps = wps.filter((wp, idx) => !visitedFlags[idx]);

    const latlngs = [];
    activeWps.forEach((wp) => {
        const lat = safeNum(wp.lat, 0);
        const lon = safeNum(wp.lon, 0);
        if (!lat || !lon) return;
        latlngs.push([lat, lon]);
    });
    if (!latlngs.length) return;

    routePolyline = L.polyline(latlngs, {
        color: "#ff6b00",
        weight: 4,
        opacity: 0.9,
        dashArray: "6, 4",
    }).addTo(map);

    const currentIdx = route.current_index || 0;
    let activeCurrentIdx = 0;
    let countNonVisited = 0;
    for (let i = 0; i < wps.length; i++) {
        if (visitedFlags[i]) continue;
        if (i === currentIdx) {
            activeCurrentIdx = countNonVisited;
        }
        countNonVisited++;
    }

    latlngs.forEach((pt, idx) => {
        const marker = L.marker(pt, { icon: createWaypointIcon(idx + 1, activeCurrentIdx === idx) }).addTo(map);
        routeWaypointMarkers.push(marker);
    });
}

// ------------------------
// Mission polygon render
// ------------------------
function renderMissionPolygon(coords) {
    if (missionLayer) {
        drawnItems.removeLayer(missionLayer);
        missionLayer = null;
    }

    if (!coords || coords.length < 3) {
        updateMissionInfo([], NaN);
        return;
    }

    const latlngs = coords.map((c) => L.latLng(c[0], c[1]));
    missionLayer = L.polygon(latlngs, { color: "#3498db", fillOpacity: 0.2 });
    drawnItems.addLayer(missionLayer);

    let area = NaN;
    try {
        if (L.GeometryUtil) area = L.GeometryUtil.geodesicArea(latlngs);
    } catch (_) {
        area = NaN;
    }

    updateMissionInfo(coords, area);
}

// ------------------------
// Goto
// ------------------------
function toggleGotoMode(enable) {
    gotoMode = !!enable;
    const gotoBtn = getEl("gotoBtn");
    if (!gotoBtn) return;

    if (gotoMode) {
        gotoBtn.classList.add("active");
        gotoBtn.textContent = "🎯 Hedef Seçin (Haritaya Tıklayın)";
        map.getContainer().style.cursor = "crosshair";
    } else {
        gotoBtn.classList.remove("active");
        gotoBtn.textContent = "🎯 Hedefe Git";
        map.getContainer().style.cursor = "";
    }
}

function sendGotoCommand(lat, lon, alt = null, heading = null) {
    const payload = { type: "command", command: "goto", lat, lon, timestamp: nowMs() };
    if (Number.isFinite(alt)) payload.alt = alt;
    if (Number.isFinite(heading)) payload.heading = heading;
    sendToROS(payload);

    const extra = [];
    if (Number.isFinite(alt)) extra.push(`Alt: ${alt}m`);
    if (Number.isFinite(heading)) extra.push(`Heading: ${heading}°`);
    const extraStr = extra.length ? ` (${extra.join(" | ")})` : "";
    updateStatus(`Hedefe gidiliyor: ${lat.toFixed(6)}, ${lon.toFixed(6)}${extraStr}`, "info");
}

function handleWaypointSet(data) {
    const lat = safeNum(data.lat, 0);
    const lon = safeNum(data.lon, 0);
    const alt = safeNum(data.alt, 0);
    const headingVal = safeNum(data.heading, NaN);
    const heading = Number.isFinite(headingVal) ? headingVal : null;

    if (lat === 0 && lon === 0) return;

    if (targetMarker) targetMarker.setLatLng([lat, lon]);
    else targetMarker = L.marker([lat, lon], { icon: targetIcon }).addTo(map);

    const headingStr = heading !== null ? `<br/>Heading: ${heading.toFixed(1)}°` : "";
    targetMarker.setPopupContent(
        `<b>📍 Hedef Nokta</b><br/>Lat: ${lat.toFixed(6)}<br/>Lon: ${lon.toFixed(6)}<br/>Alt: ${alt.toFixed(1)}m${headingStr}`
    );
}

// ------------------------
// WebSocket
// ------------------------
const protocol = window.location.protocol === "https:" ? "wss" : "ws";
const wsUrl = `${protocol}://${window.location.host}/ws`;

function handleDronePositionPayload(data) {
    updateDronePosition(
        safeNum(data.lat, 0),
        safeNum(data.lon, 0),
        safeNum(data.alt, 0),
        !!data.armed,
        data.mode || "-",
        !!data.connected,
        safeNum(data.rel_alt, 0),
        safeNum(data.ground_speed, 0),
        safeNum(data.vz, 0),
        safeNum(data.heading_deg, 0)
    );
    applyCameraFOV(data.camera_fov);
}

function connectWebSocket() {
    if (connecting) return;
    if (ws && (ws.readyState === WebSocket.OPEN || ws.readyState === WebSocket.CONNECTING)) return;

    connecting = true;
    updateStatus("ROS bağlantısı kuruluyor...", "info");

    ws = new WebSocket(wsUrl);

    ws.onopen = () => {
        connecting = false;
        lastMessageAt = nowMs();
        updateStatus("Bağlı", "success");
        console.log("WS connected:", wsUrl);
    };

    ws.onmessage = (evt) => {
        lastMessageAt = nowMs();

        let data = null;
        try {
            data = JSON.parse(evt.data);
        } catch (e) {
            console.warn("Invalid JSON payload:", evt.data);
            return;
        }

        if (data.type === "drone_position") {
            handleDronePositionPayload(data);
        } else if (data.type === "initial_state") {
            handleDronePositionPayload(data);
            if (data.mission_area && data.mission_area.length >= 3) renderMissionPolygon(data.mission_area);
            if (data.target_plate) {
                targetPlate = data.target_plate;
                updateTargetPlateDisplay();
            }
        } else if (data.type === "status") {
            if (data.uav_status) updateStatus(data.uav_status, data.success ? "success" : "error");
        } else if (data.type === "waypoint_set") {
            handleWaypointSet(data);
        } else if (data.type === "mission_area_ack") {
            if (data.coordinates && data.coordinates.length >= 3) renderMissionPolygon(data.coordinates);
            if (data.target_plate !== undefined) {
                targetPlate = data.target_plate;
                updateTargetPlateDisplay();
            }
            updateStatus(data.message || "Görev alanı güncellendi", data.success ? "success" : "error");
        } else if (data.type === "geolocated_detections") {
            handleGeolocatedDetections(data);
        } else if ((data.type === "uav_route_state" || data.type === "route_state") && data.waypoints) {
            renderRouteState(data);
        } else if (data.type === "car_detections") {
            handleCarDetections(data);
        } else if (data.type === "target_plate_found") {
            handleTargetPlateFound(data);
        } else if (data.type === "target_plate_set") {
            if (data.plate) {
                targetPlate = data.plate;
                updateTargetPlateDisplay();
            }
        } else if (data.lat !== undefined && data.lon !== undefined) {
            handleDetection(data);
        }
    };

    ws.onclose = () => {
        connecting = false;
        updateStatus("Bağlantı Kesildi", "error");
        console.log("WS closed");

        if (reconnectTimer) clearTimeout(reconnectTimer);
        reconnectTimer = setTimeout(connectWebSocket, 1000);
    };

    ws.onerror = (error) => {
        connecting = false;
        updateStatus("Bağlantı Hatası", "error");
        console.error("WS error:", error);
    };
}

// Force reconnect if stale
setInterval(() => {
    const t = nowMs();
    if (ws && ws.readyState === WebSocket.OPEN && t - lastMessageAt > staleTimeoutMs) {
        console.warn("WS stale -> reconnect");
        ws.close();
    }
}, 2000);

// ------------------------
// HTTP polling for status
// ------------------------
async function pollStatus() {
    try {
        const resp = await fetch("/status");
        if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
        const data = await resp.json();
        handleDronePositionPayload(data);
        if (data.mission_area && data.mission_area.length >= 3) renderMissionPolygon(data.mission_area);
    } catch (e) {
        console.warn("Status poll failed:", e);
    }
}
setInterval(pollStatus, 400);
pollStatus();

// ------------------------
// Send to ROS
// ------------------------
function sendToROS(obj) {
    const t = nowMs();
    if (t - lastSendAt < minSendIntervalMs) return;
    lastSendAt = t;

    if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify(obj));
    } else {
        updateStatus("Bağlantı yok, yeniden bağlanılıyor...", "error");
        connectWebSocket();
    }
}

function sendMissionArea(coords, altitude = 50, plate = null) {
    sendToROS({ type: "mission_area", coordinates: coords, altitude: altitude, target_plate: plate, timestamp: nowMs() });
}

// ------------------------
// Buttons / UI events
// ------------------------
const takeoffBtn = getEl("takeoffBtn");
if (takeoffBtn) {
    takeoffBtn.addEventListener("click", function () {
        const altitude = prompt("Kalkış yüksekliği (metre):", "10");
        if (altitude === null) return;
        const alt = parseFloat(altitude);
        if (!Number.isFinite(alt) || alt <= 0 || alt > 100) {
            updateStatus("Geçersiz yükseklik (1-100m arası olmalı)", "error");
            return;
        }
        sendToROS({ type: "command", command: "takeoff", altitude: alt, timestamp: nowMs() });
        updateStatus(`Kalkış komutu gönderildi (${alt}m)...`, "info");
    });
}

const gotoBtn = getEl("gotoBtn");
if (gotoBtn) {
    gotoBtn.addEventListener("click", function () {
        toggleGotoMode(!gotoMode);
    });
}

const cancelMissionBtn = getEl("cancelMissionBtn");
if (cancelMissionBtn) {
    cancelMissionBtn.addEventListener("click", function () {
        if (!confirm("Görev iptal edilip home noktasına dönülecek. Onaylıyor musunuz?")) return;
        sendToROS({ type: "command", command: "cancel_mission", timestamp: nowMs() });
        updateStatus("Görev iptal ediliyor...", "info");
    });
}

// ------------------------
// Start
// ------------------------
connectWebSocket();
