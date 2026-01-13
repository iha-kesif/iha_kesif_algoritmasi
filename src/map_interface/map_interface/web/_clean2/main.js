/* global L */

// ════════════════════════════════════════════════════════════════════════════
// UAV Keşif Haritası - Temiz Frontend
// ════════════════════════════════════════════════════════════════════════════

// ─────────────────────────────────────────────────────────────────────────────
// Helpers
// ─────────────────────────────────────────────────────────────────────────────
const getEl = (id) => document.getElementById(id);
const setText = (id, text) => { const el = getEl(id); if (el) el.textContent = text; };
const setHTML = (id, html) => { const el = getEl(id); if (el) el.innerHTML = html; };
const nowMs = () => Date.now();
const safeNum = (x, fallback = 0) => { const n = Number(x); return Number.isFinite(n) ? n : fallback; };

// ─────────────────────────────────────────────────────────────────────────────
// Map Initialization
// ─────────────────────────────────────────────────────────────────────────────
const map = L.map("map").setView([41.027918950811234, 28.884249490322418], 15);

L.tileLayer("https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png", {
    maxZoom: 19,
    attribution: "© OpenStreetMap",
}).addTo(map);

// ─────────────────────────────────────────────────────────────────────────────
// State
// ─────────────────────────────────────────────────────────────────────────────
let missionLayer = null;
let droneMarker = null;
let targetMarker = null;
let routePolyline = null;
let routeWaypointMarkers = [];
let carMarkers = {};
let scannedCarMarkers = {};
let gotoMode = false;
let targetPlate = null;
let pendingMissionCoords = null;
let pendingMissionArea = NaN;

// WebSocket
let ws = null;
let connecting = false;
let reconnectTimer = null;
let lastMessageAt = nowMs();
const staleTimeoutMs = 5000;

// ─────────────────────────────────────────────────────────────────────────────
// Icons
// ─────────────────────────────────────────────────────────────────────────────
function createDroneIcon(headingDeg = 0) {
    const normalized = ((headingDeg % 360) + 360) % 360;
    return L.divIcon({
        className: "drone-icon",
        html: `<div class="drone-icon-wrap" style="transform:rotate(${normalized}deg)">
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
        </div>`,
        iconSize: [44, 44],
        iconAnchor: [22, 22],
    });
}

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

function createWaypointIcon(index, isActive = false) {
    return L.divIcon({
        className: "route-waypoint-icon",
        html: `<div class="route-waypoint ${isActive ? "active" : ""}"><span>${index}</span></div>`,
        iconSize: [28, 28],
        iconAnchor: [14, 14],
    });
}

// ─────────────────────────────────────────────────────────────────────────────
// Draw Controls
// ─────────────────────────────────────────────────────────────────────────────
const drawnItems = new L.FeatureGroup();
map.addLayer(drawnItems);

const drawControl = new L.Control.Draw({
    position: "topright",
    draw: {
        polygon: false,
        rectangle: { shapeOptions: { color: "#38bdf8", fillOpacity: 0.15 } },
        circle: false,
        circlemarker: false,
        marker: false,
        polyline: false,
    },
    edit: { featureGroup: drawnItems, remove: true },
});
map.addControl(drawControl);

// ─────────────────────────────────────────────────────────────────────────────
// Mission Area Events
// ─────────────────────────────────────────────────────────────────────────────
map.on(L.Draw.Event.CREATED, function (event) {
    const layer = event.layer;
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
    } catch (_) { }

    updateMissionDisplay(area);
    pendingMissionCoords = coords;
    pendingMissionArea = area;
    showPlateModal(area);
});

map.on(L.Draw.Event.DELETED, function () {
    missionLayer = null;
    targetPlate = null;
    updateMissionDisplay(NaN);
    updateTargetPlateDisplay();
    sendMissionArea([]);
});

map.on(L.Draw.Event.EDITED, function (e) {
    const layers = e.layers ? e.layers.getLayers() : [];
    layers.forEach((layer) => {
        if (layer === missionLayer) {
            const latlngs = layer.getLatLngs()?.[0] || layer.getLatLngs();
            if (latlngs && latlngs.length >= 3) {
                const area = L.GeometryUtil.geodesicArea(latlngs);
                updateMissionDisplay(area);
            }
        }
    });
});

// Live area during drawing
map.on("draw:drawvertex", updateLiveArea);
map.on("draw:editvertex", updateLiveArea);

function updateLiveArea(e) {
    try {
        if (e.layer && e.layer.getLatLngs) {
            const latlngs = e.layer.getLatLngs()[0] || e.layer.getLatLngs();
            if (latlngs && latlngs.length >= 3 && L.GeometryUtil) {
                const area = L.GeometryUtil.geodesicArea(latlngs);
                setText("liveArea", `Canlı Alan: ${area.toFixed(0)} m²`);
            }
        }
    } catch (_) { }
}

// ─────────────────────────────────────────────────────────────────────────────
// Modal Functions
// ─────────────────────────────────────────────────────────────────────────────
function showPlateModal(area) {
    const modal = getEl("plateModal");
    const areaInfo = getEl("modalAreaInfo");
    const plateInput = getEl("targetPlateInput");

    if (modal) {
        modal.style.display = "flex";
        // Kısa bir gecikme ile active class ekle (animasyon için)
        setTimeout(() => modal.classList.add("active"), 10);
        
        if (areaInfo && Number.isFinite(area)) {
            areaInfo.textContent = `Alan: ${area.toFixed(0)} m² (${(area / 1e6).toFixed(3)} km²)`;
        }
        if (plateInput) {
            plateInput.value = "";
            setTimeout(() => plateInput.focus(), 100);
        }
    }
}

function hidePlateModal() {
    const modal = getEl("plateModal");
    if (modal) {
        modal.classList.remove("active");
        setTimeout(() => modal.style.display = "none", 300);
    }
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
    updateMissionDisplay(NaN);
}

function isValidTurkishPlate(plate) {
    return /^[0-9]{2}[A-Z]{1,3}[0-9]{2,4}$/.test(plate);
}

// ─────────────────────────────────────────────────────────────────────────────
// UI Updates
// ─────────────────────────────────────────────────────────────────────────────
function updateStatus(message, level = "info") {
    const statusEl = getEl("connectionStatus");
    const dotEl = getEl("connectionDot");
    const missionStatusEl = getEl("missionStatus");

    if (statusEl) statusEl.textContent = message;
    if (dotEl) {
        dotEl.classList.toggle("connected", level === "success");
    }
    if (missionStatusEl) missionStatusEl.textContent = message;
}

function updateMissionDisplay(area) {
    const areaEl = getEl("missionArea");
    const liveEl = getEl("liveArea");
    const waypointEl = getEl("waypointCount");

    if (!Number.isFinite(area)) {
        if (areaEl) areaEl.textContent = "-";
        if (liveEl) liveEl.textContent = "-";
    } else {
        const m2 = area.toFixed(0);
        const km2 = (area / 1e6).toFixed(3);
        if (areaEl) areaEl.textContent = `${m2} m²`;
        if (liveEl) liveEl.textContent = `${m2} m²`;
    }
}

function updateTargetPlateDisplay() {
    const display = getEl("targetPlateDisplay");
    const clearBtn = getEl("clearTargetPlateBtn");

    if (display) {
        if (targetPlate) {
            display.textContent = targetPlate;
            display.classList.remove("not-set");
            if (clearBtn) clearBtn.style.display = "block";
        } else {
            display.textContent = "Seçilmedi";
            display.classList.add("not-set");
            if (clearBtn) clearBtn.style.display = "none";
        }
    }
}

function clearTargetPlate() {
    targetPlate = null;
    updateTargetPlateDisplay();
    sendToROS({ type: "command", command: "set_target_plate", plate: null });
}

function handleTargetPlateFound(data) {
    const display = getEl("targetPlateDisplay");

    if (data.plate) targetPlate = data.plate;

    if (display) {
        display.textContent = `✅ ${data.plate}`;
        display.classList.remove("not-set");
        display.classList.add("found");
    }
    updateStatus("Hedef plaka bulundu! RTL başlatılıyor...", "success");
}

// ─────────────────────────────────────────────────────────────────────────────
// Drone Updates
// ─────────────────────────────────────────────────────────────────────────────
function updateDronePosition(lat, lon, alt, armed, mode, connected, relAlt, groundSpeed, vz, headingDeg) {
    lastMessageAt = nowMs();

    // Update telemetry panel
    setText("dronePosition", `${safeNum(lat).toFixed(5)}°, ${safeNum(lon).toFixed(5)}°`);
    setText("droneRelAlt", `${safeNum(relAlt).toFixed(1)}m`);
    setText("droneAltitude", `${safeNum(alt).toFixed(1)}m`);
    setText("droneSpeed", `${safeNum(groundSpeed).toFixed(1)}m/s`);
    setText("droneVSpeed", `${safeNum(vz).toFixed(1)}m/s`);
    setText("droneArmed", armed ? "ARM" : "DISARM");
    setText("droneMode", mode || "-");

    const connIcon = getEl("connectionIcon");
    const connDot = getEl("connectionDot");

    if (connIcon) {
        connIcon.textContent = connected ? "✅" : "❌";
    }

    if (connDot) {
        connDot.classList.toggle("connected", connected);
    }

    // Update marker
    const alat = safeNum(lat, 0);
    const alon = safeNum(lon, 0);
    if (alat !== 0 || alon !== 0) {
        const icon = createDroneIcon(headingDeg);
        if (!droneMarker) {
            droneMarker = L.marker([alat, alon], { icon }).addTo(map);
            map.setView([alat, alon], 16);
        } else {
            droneMarker.setLatLng([alat, alon]);
            droneMarker.setIcon(icon);
        }
    }

    // Status
    if (connected) {
        updateStatus(armed ? `${mode} - ARM` : `${mode} - DISARM`, armed ? "success" : "info");
    } else {
        updateStatus("Bağlantı yok", "error");
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Route Visualization
// ─────────────────────────────────────────────────────────────────────────────
function clearRouteLayers() {
    if (routePolyline) {
        map.removeLayer(routePolyline);
        routePolyline = null;
    }
    routeWaypointMarkers.forEach((m) => map.removeLayer(m));
    routeWaypointMarkers = [];
}

function renderRouteState(route) {
    clearRouteLayers();

    const wps = Array.isArray(route?.waypoints) ? route.waypoints : [];
    
    // Waypoint sayısını güncelle
    const wpCountEl = getEl("waypointCount");
    if (wpCountEl) wpCountEl.textContent = wps.length > 0 ? `${wps.length} nokta` : "-";
    
    if (!wps.length) return;

    // Filter visited waypoints
    const activeWps = wps.filter((wp, idx) => {
        if (wp.is_visited) return false;
        if (Number.isFinite(route?.current_index) && idx < route.current_index) return false;
        return true;
    });

    const latlngs = activeWps.map(wp => [safeNum(wp.lat), safeNum(wp.lon)]).filter(p => p[0] && p[1]);
    if (!latlngs.length) return;

    routePolyline = L.polyline(latlngs, {
        color: "#ff6b00",
        weight: 4,
        opacity: 0.9,
        dashArray: "6, 4",
    }).addTo(map);

    latlngs.forEach((pt, idx) => {
        const marker = L.marker(pt, { icon: createWaypointIcon(idx + 1, idx === 0) }).addTo(map);
        routeWaypointMarkers.push(marker);
    });
}

// ─────────────────────────────────────────────────────────────────────────────
// Car Markers
// ─────────────────────────────────────────────────────────────────────────────
function clearCarMarkers() {
    Object.values(carMarkers).forEach((m) => map.removeLayer(m));
    carMarkers = {};
    Object.values(scannedCarMarkers).forEach((m) => map.removeLayer(m));
    scannedCarMarkers = {};
}

function handleCarDetections(payload) {
    if (!payload) return;
    clearCarMarkers();

    const pending = Array.isArray(payload.cars) ? payload.cars : [];
    const scanned = Array.isArray(payload.scanned) ? payload.scanned : [];

    pending.forEach((car, idx) => {
        const lat = safeNum(car.lat);
        const lon = safeNum(car.lon);
        if (!lat || !lon) return;

        const info = `<b>🚗 Araba</b><br/>Konum: ${lat.toFixed(6)}, ${lon.toFixed(6)}${car.text ? `<br/>Plaka: ${car.text}` : ""}`;
        const m = L.marker([lat, lon], { icon: carIcon }).addTo(map).bindPopup(info);
        carMarkers[`car_${idx}`] = m;
    });

    scanned.forEach((car, idx) => {
        const lat = safeNum(car.lat);
        const lon = safeNum(car.lon);
        if (!lat || !lon) return;

        const info = `<b>✅ Taranan Araba</b><br/>Konum: ${lat.toFixed(6)}, ${lon.toFixed(6)}${car.text ? `<br/>Plaka: ${car.text}` : ""}`;
        const m = L.marker([lat, lon], { icon: scannedCarIcon }).addTo(map).bindPopup(info);
        scannedCarMarkers[`scanned_${idx}`] = m;
    });
}

// ─────────────────────────────────────────────────────────────────────────────
// Mission Polygon
// ─────────────────────────────────────────────────────────────────────────────
function renderMissionPolygon(coords) {
    if (missionLayer) {
        drawnItems.removeLayer(missionLayer);
        missionLayer = null;
    }

    if (!coords || coords.length < 3) {
        updateMissionDisplay(NaN);
        return;
    }

    const latlngs = coords.map((c) => L.latLng(c[0], c[1]));
    missionLayer = L.polygon(latlngs, { color: "#38bdf8", fillOpacity: 0.15 });
    drawnItems.addLayer(missionLayer);

    let area = NaN;
    try {
        if (L.GeometryUtil) area = L.GeometryUtil.geodesicArea(latlngs);
    } catch (_) { }

    updateMissionDisplay(area);
}

// ─────────────────────────────────────────────────────────────────────────────
// Goto Mode
// ─────────────────────────────────────────────────────────────────────────────
function toggleGotoMode(enable) {
    gotoMode = !!enable;
    const gotoBtn = getEl("gotoBtn");
    if (!gotoBtn) return;

    if (gotoMode) {
        gotoBtn.classList.add("active");
        gotoBtn.innerHTML = "🎯 <span>Haritaya Tıklayın</span>";
        map.getContainer().style.cursor = "crosshair";
    } else {
        gotoBtn.classList.remove("active");
        gotoBtn.innerHTML = "🎯 <span>Hedefe Git</span>";
        map.getContainer().style.cursor = "";
    }
}

map.on("click", function (e) {
    if (!gotoMode) return;

    const lat = e.latlng.lat;
    const lon = e.latlng.lng;

    const altStr = prompt("Hedef irtifa (metre):", "30");
    const alt = altStr ? parseFloat(altStr) : null;

    sendGotoCommand(lat, lon, alt);

    if (targetMarker) {
        targetMarker.setLatLng([lat, lon]);
    } else {
        targetMarker = L.marker([lat, lon], { icon: targetIcon }).addTo(map);
    }
    targetMarker.bindPopup(`<b>📍 Hedef</b><br/>${lat.toFixed(6)}, ${lon.toFixed(6)}`);

    toggleGotoMode(false);
});

function sendGotoCommand(lat, lon, alt = null) {
    const payload = { type: "command", command: "goto", lat, lon, timestamp: nowMs() };
    if (Number.isFinite(alt)) payload.alt = alt;
    sendToROS(payload);
    updateStatus(`Hedefe gidiliyor: ${lat.toFixed(6)}, ${lon.toFixed(6)}`, "info");
}

// ─────────────────────────────────────────────────────────────────────────────
// WebSocket
// ─────────────────────────────────────────────────────────────────────────────
const protocol = window.location.protocol === "https:" ? "wss" : "ws";
const wsUrl = `${protocol}://${window.location.host}/ws`;

function connectWebSocket() {
    if (connecting) return;
    if (ws && (ws.readyState === WebSocket.OPEN || ws.readyState === WebSocket.CONNECTING)) return;

    connecting = true;
    updateStatus("Bağlanıyor...", "info");

    ws = new WebSocket(wsUrl);

    ws.onopen = () => {
        connecting = false;
        lastMessageAt = nowMs();
        updateStatus("Bağlı", "success");
    };

    ws.onmessage = (evt) => {
        lastMessageAt = nowMs();

        let data;
        try {
            data = JSON.parse(evt.data);
        } catch (e) {
            return;
        }

        switch (data.type) {
            case "drone_position":
            case "initial_state":
                updateDronePosition(
                    safeNum(data.lat), safeNum(data.lon), safeNum(data.alt),
                    !!data.armed, data.mode || "-", !!data.connected,
                    safeNum(data.rel_alt), safeNum(data.ground_speed),
                    safeNum(data.vz), safeNum(data.heading_deg)
                );
                if (data.mission_area?.length >= 3) renderMissionPolygon(data.mission_area);
                if (data.target_plate) {
                    targetPlate = data.target_plate;
                    updateTargetPlateDisplay();
                }
                break;
            case "mission_area_ack":
                if (data.coordinates?.length >= 3) renderMissionPolygon(data.coordinates);
                if (data.target_plate !== undefined) {
                    targetPlate = data.target_plate;
                    updateTargetPlateDisplay();
                }
                updateStatus(data.message || "Görev alanı güncellendi", data.success ? "success" : "error");
                break;
            case "uav_route_state":
            case "route_state":
                renderRouteState(data);
                break;
            case "car_detections":
                handleCarDetections(data);
                break;
            case "target_plate_found":
                handleTargetPlateFound(data);
                break;
            case "target_plate_set":
                if (data.plate) {
                    targetPlate = data.plate;
                    updateTargetPlateDisplay();
                }
                break;
            case "status":
                if (data.uav_status) updateStatus(data.uav_status, data.success ? "success" : "error");
                break;
        }
    };

    ws.onclose = () => {
        connecting = false;
        updateStatus("Bağlantı Kesildi", "error");
        if (reconnectTimer) clearTimeout(reconnectTimer);
        reconnectTimer = setTimeout(connectWebSocket, 1000);
    };

    ws.onerror = () => {
        connecting = false;
        updateStatus("Bağlantı Hatası", "error");
    };
}

// Stale check
setInterval(() => {
    if (ws && ws.readyState === WebSocket.OPEN && nowMs() - lastMessageAt > staleTimeoutMs) {
        ws.close();
    }
}, 2000);

// ─────────────────────────────────────────────────────────────────────────────
// Send to ROS
// ─────────────────────────────────────────────────────────────────────────────
function sendToROS(obj) {
    if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify(obj));
    } else {
        updateStatus("Bağlantı yok...", "error");
        connectWebSocket();
    }
}

function sendMissionArea(coords) {
    sendToROS({ type: "mission_area", coordinates: coords, timestamp: nowMs() });
}

function sendMissionAreaWithPlate(coords, altitude, plate) {
    sendToROS({ type: "mission_area", coordinates: coords, altitude, target_plate: plate, timestamp: nowMs() });
}

// ─────────────────────────────────────────────────────────────────────────────
// Status Polling (backup)
// ─────────────────────────────────────────────────────────────────────────────
async function pollStatus() {
    try {
        const resp = await fetch("/status");
        if (!resp.ok) return;
        const data = await resp.json();
        updateDronePosition(
            safeNum(data.lat), safeNum(data.lon), safeNum(data.alt),
            !!data.armed, data.mode || "-", !!data.connected,
            safeNum(data.rel_alt), safeNum(data.ground_speed),
            safeNum(data.vz), safeNum(data.heading_deg)
        );
        if (data.mission_area?.length >= 3) renderMissionPolygon(data.mission_area);
    } catch (_) { }
}
setInterval(pollStatus, 500);

// ─────────────────────────────────────────────────────────────────────────────
// Button Events
// ─────────────────────────────────────────────────────────────────────────────
document.addEventListener("DOMContentLoaded", function () {
    // Takeoff
    const takeoffBtn = getEl("takeoffBtn");
    if (takeoffBtn) {
        takeoffBtn.addEventListener("click", function () {
            const altitude = prompt("Kalkış yüksekliği (metre):", "10");
            if (altitude === null) return;
            const alt = parseFloat(altitude);
            if (!Number.isFinite(alt) || alt <= 0 || alt > 100) {
                updateStatus("Geçersiz yükseklik (1-100m)", "error");
                return;
            }
            sendToROS({ type: "command", command: "takeoff", altitude: alt, timestamp: nowMs() });
            updateStatus(`Kalkış: ${alt}m`, "info");
        });
    }

    // Goto
    const gotoBtn = getEl("gotoBtn");
    if (gotoBtn) {
        gotoBtn.addEventListener("click", () => toggleGotoMode(!gotoMode));
    }

    // Cancel Mission
    const cancelMissionBtn = getEl("cancelMissionBtn");
    if (cancelMissionBtn) {
        cancelMissionBtn.addEventListener("click", function () {
            if (!confirm("Görev iptal edilip eve dönülecek. Onaylıyor musunuz?")) return;
            sendToROS({ type: "command", command: "cancel_mission", timestamp: nowMs() });
            updateStatus("Görev iptal ediliyor...", "info");
        });
    }

    // Modal buttons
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

    // Initialize
    updateTargetPlateDisplay();
});

// ─────────────────────────────────────────────────────────────────────────────
// Start
// ─────────────────────────────────────────────────────────────────────────────
connectWebSocket();
pollStatus();
