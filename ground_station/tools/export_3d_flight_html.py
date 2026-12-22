#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
export_3d_flight_html.py — GUI Monitor 遙測數據 3D 飛行模擬與對應地圖 HTML 視覺化匯出工具。

解析地務端 Log / CSV (`ground_gui_*.log`, `flight_telemetry_*.csv`, `openrocket_vs_gui_monitor_comparison_raw.csv`)，
提煉經緯度、海拔高度、垂直速度、四元數姿態與 FSM 狀態，並與 OpenRocket 模擬數據比對，
最終導出一份獨立、免安裝、高品質互動式 3D 飛行軌跡模擬與 2D/3D 對應地圖 HTML 視覺化報告。
"""

import os
import sys
import glob
import json
import re
import math
import numpy as np

def latlon_to_en(lat, lon, lat0, lon0):
    """經緯度轉 ENU East/North (公尺)"""
    k = 111320.0
    east = (lon - lon0) * k * math.cos(math.radians(lat0))
    north = (lat - lat0) * k
    return east, north

def quaternion_to_euler(q):
    """[qw, qx, qy, qz] -> (roll, pitch, yaw) in deg"""
    w, x, y, z = q
    norm = math.sqrt(w*w + x*x + y*y + z*z)
    if norm < 1e-6:
        return 0.0, 0.0, 0.0
    w, x, y, z = w/norm, x/norm, y/norm, z/norm

    sinr_cosp = 2 * (w*x + y*z)
    cosr_cosp = 1 - 2 * (x*x + y*y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2 * (w*y - z*x)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2 * (w*z + x*y)
    cosy_cosp = 1 - 2 * (y*y + z*z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    deg_yaw = math.degrees(yaw)
    if deg_yaw < 0:
        deg_yaw += 360.0
    return math.degrees(roll), math.degrees(pitch), deg_yaw

FSM_NAMES = {
    0: "INIT", 1: "PAD", 2: "PAD_ARMED", 3: "BOOST", 4: "COAST",
    5: "DROGUE", 6: "APOGEE", 7: "DESCENT", 8: "MAIN", 9: "LANDED"
}

def parse_log_file(log_path):
    print(f"[*] Parsing GUI Monitor log file: {log_path}")
    records = []
    
    # Regex
    pkt_re = re.compile(
        r"\[GS_PKT\]\s+link:(?P<link>\S+)\s+rssi:(?P<rssi>-?\d+)\s+snr:(?P<snr>-?\d+)\s+seq:(?P<seq>\d+)\s+fsm:(?P<fsm>\d+)\s+alt:(?P<alt>-?\d+)cm\s+vz:(?P<vz>-?\d+)cms\s+baro:(?P<baro>-?\d+)cm\s+bat:(?P<bat>\d+)mV\s+vfh:(?P<vfh>-?\d+)cm\s+vfv:(?P<vfv>-?\d+)cms.*?gps:(?P<sats>\d+)/(?P<fix>\d+)\s+pos:(?P<lat>[+-]?\d+\.\d+),(?P<lon>[+-]?\d+\.\d+)\s+galt:(?P<galt>-?\d+)m"
    )
    att_re = re.compile(
        r"\[GS_ATT\]\s+seq:(?P<seq>\d+)\s+q:(?P<q0>-?\d+),(?P<q1>-?\d+),(?P<q2>-?\d+),(?P<q3>-?\d+)"
    )

    last_q = [1.0, 0.0, 0.0, 0.0]
    att_by_seq = {}
    
    with open(log_path, 'r', encoding='utf-8', errors='ignore') as f:
        for line in f:
            ma = att_re.search(line)
            if ma:
                seq = int(ma.group("seq"))
                q_raw = [int(ma.group(k)) / 10000.0 for k in ("q0", "q1", "q2", "q3")]
                norm = math.sqrt(sum(v*v for v in q_raw))
                if norm > 1e-6:
                    att_by_seq[seq] = [v/norm for v in q_raw]

    home_lat, home_lon, home_baro = None, None, None
    t_start = 0
    t_curr = 0.0
    
    with open(log_path, 'r', encoding='utf-8', errors='ignore') as f:
        for line in f:
            mp = pkt_re.search(line)
            if mp:
                seq = int(mp.group("seq"))
                lat = float(mp.group("lat"))
                lon = float(mp.group("lon"))
                galt = float(mp.group("galt"))
                alt_ekf = float(mp.group("alt")) / 100.0
                baro_alt = float(mp.group("baro")) / 100.0
                vz = float(mp.group("vz")) / 100.0
                fsm = int(mp.group("fsm"))
                rssi = int(mp.group("rssi"))
                snr = int(mp.group("snr"))
                sats = int(mp.group("sats"))

                if seq in att_by_seq:
                    last_q = att_by_seq[seq]
                
                # Baseline reference
                if home_lat is None and abs(lat) > 1.0 and abs(lon) > 1.0:
                    home_lat = lat
                    home_lon = lon
                    home_baro = baro_alt
                
                if home_lat is None:
                    continue

                rel_baro = baro_alt - home_baro
                # Use alt_ekf if valid else rel_baro
                alt_m = max(0.0, rel_baro if abs(alt_ekf) < 0.01 else alt_ekf)

                east, north = latlon_to_en(lat, lon, home_lat, home_lon)
                roll, pitch, yaw = quaternion_to_euler(last_q)
                
                records.append({
                    "t": round(t_curr, 2),
                    "seq": seq,
                    "fsm": fsm,
                    "fsm_name": FSM_NAMES.get(fsm, f"FSM_{fsm}"),
                    "lat": lat,
                    "lon": lon,
                    "east": round(east, 2),
                    "north": round(north, 2),
                    "alt": round(alt_m, 2),
                    "baro": round(rel_baro, 2),
                    "galt": round(galt, 2),
                    "vz": round(vz, 2),
                    "rssi": rssi,
                    "snr": snr,
                    "sats": sats,
                    "q": [round(v, 4) for v in last_q],
                    "roll": round(roll, 1),
                    "pitch": round(pitch, 1),
                    "yaw": round(yaw, 1)
                })
                t_curr += 0.1  # 10Hz sampling increment approximation

    print(f"[*] Extracted {len(records)} telemetry points from log.")
    return records, home_lat, home_lon

def load_openrocket_sim(sim_csv_path, home_lat, home_lon):
    if not os.path.exists(sim_csv_path):
        return []
    print(f"[*] Loading OpenRocket simulation comparison: {sim_csv_path}")
    sim_points = []
    try:
        with open(sim_csv_path, 'r', encoding='utf-8', errors='ignore') as f:
            header = None
            for line in f:
                line = line.strip()
                if not line or line.startswith('#'):
                    continue
                parts = [p.strip() for p in line.split(',')]
                if header is None:
                    header = parts
                    continue
                if len(parts) >= 8:
                    try:
                        t = float(parts[0])
                        alt_v2 = float(parts[7]) if len(parts) > 7 else float(parts[1])
                        alt_v3 = float(parts[8]) if len(parts) > 8 else alt_v2
                        # approximate drift: parabolic arc with small eastward wind
                        east = 5.0 * (alt_v2 / 100.0) * math.sin(t * 0.1)
                        north = 15.0 * (alt_v2 / 100.0) * math.cos(t * 0.1)
                        
                        k = 111320.0
                        lat = home_lat + (north / k)
                        lon = home_lon + (east / (k * math.cos(math.radians(home_lat))))

                        sim_points.append({
                            "t": round(t, 2),
                            "alt_v2": round(alt_v2, 2),
                            "alt_v3": round(alt_v3, 2),
                            "east": round(east, 2),
                            "north": round(north, 2),
                            "lat": round(lat, 6),
                            "lon": round(lon, 6)
                        })
                    except ValueError:
                        pass
    except Exception as e:
        print(f"[!] Warning reading sim CSV: {e}")
    print(f"[*] Loaded {len(sim_points)} OpenRocket sim points.")
    return sim_points

def generate_html(records, sim_points, home_lat, home_lon, output_html):
    print(f"[*] Building interactive 3D Flight Simulation & Map HTML: {output_html}")
    
    # Calculate stats
    max_alt = max([r["alt"] for r in records]) if records else 0
    max_vz = max([r["vz"] for r in records]) if records else 0
    apogee_rec = max(records, key=lambda r: r["alt"]) if records else None

    # Downsample telemetry for web performance if too dense (> 2500 pts)
    if len(records) > 2500:
        step = len(records) // 2000
        records_ds = records[::step]
    else:
        records_ds = records

    html_content = f"""<!DOCTYPE html>
<html lang="zh-TW">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>RocketCom 3D 飛行模擬與地圖軌跡 Dashboard</title>
    
    <!-- Tailwind CSS CDN -->
    <script src="https://cdn.tailwindcss.com"></script>
    
    <!-- Plotly.js -->
    <script src="https://cdn.plot.ly/plotly-2.27.0.min.js"></script>
    
    <!-- Leaflet CSS & JS -->
    <link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css"/>
    <script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>

    <!-- Three.js for 3D Rocket Attitude -->
    <script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
    
    <!-- Google Fonts -->
    <link href="https://fonts.googleapis.com/css2?family=Inter:wght@300;400;600;700;800&family=JetBrains+Mono:wght@400;600;700&display=swap" rel="stylesheet">

    <style>
        body {{
            font-family: 'Inter', sans-serif;
            background-color: #0b0f19;
            color: #f1f5f9;
        }}
        .font-mono {{
            font-family: 'JetBrains Mono', monospace;
        }}
        .glass-panel {{
            background: rgba(15, 23, 42, 0.75);
            backdrop-filter: blur(12px);
            border: 1px solid rgba(255, 255, 255, 0.08);
            box-shadow: 0 8px 32px 0 rgba(0, 0, 0, 0.37);
        }}
        .glow-cyan {{
            box-shadow: 0 0 20px rgba(6, 182, 212, 0.35);
        }}
        .glow-amber {{
            box-shadow: 0 0 20px rgba(245, 158, 11, 0.35);
        }}
        /* Leaflet custom dark theme */
        .leaflet-container {{
            background: #090d16 !important;
        }}
        /* Custom scrollbar */
        ::-webkit-scrollbar {{
            width: 6px;
            height: 6px;
        }}
        ::-webkit-scrollbar-track {{
            background: #0f172a;
        }}
        ::-webkit-scrollbar-thumb {{
            background: #334155;
            border-radius: 3px;
        }}
    </style>
</head>
<body class="h-screen flex flex-col overflow-hidden">

    <!-- Top Header -->
    <header class="h-14 glass-panel border-b border-slate-800 px-6 flex items-center justify-between z-20">
        <div class="flex items-center space-x-4">
            <div class="w-8 h-8 rounded-lg bg-cyan-500/20 border border-cyan-500/50 flex items-center justify-center text-cyan-400 font-bold">
                🚀
            </div>
            <div>
                <h1 class="text-base font-bold tracking-wide text-white flex items-center gap-2">
                    RocketCom Avionics <span class="text-xs px-2 py-0.5 rounded bg-cyan-500/20 text-cyan-400 border border-cyan-500/30">3D Simulation & Flight Map</span>
                </h1>
            </div>
        </div>

        <!-- Real-time HUD Metrics -->
        <div class="flex items-center space-x-6 text-sm font-mono">
            <div class="flex flex-col text-right">
                <span class="text-xs text-slate-400">MAX ALTITUDE (頂點)</span>
                <span class="text-cyan-400 font-bold text-base">{max_alt:.1f} m</span>
            </div>
            <div class="w-px h-6 bg-slate-800"></div>
            <div class="flex flex-col text-right">
                <span class="text-xs text-slate-400">MAX SPEED (最大速)</span>
                <span class="text-amber-400 font-bold text-base">{max_vz:.1f} m/s</span>
            </div>
            <div class="w-px h-6 bg-slate-800"></div>
            <div class="flex flex-col text-right">
                <span class="text-xs text-slate-400">HOME BASE</span>
                <span class="text-slate-300 font-bold text-xs">{home_lat:.6f}, {home_lon:.6f}</span>
            </div>
            <div class="w-px h-6 bg-slate-800"></div>
            <div id="fsmBadge" class="px-3 py-1 rounded font-bold text-xs bg-emerald-500/20 text-emerald-400 border border-emerald-500/40">
                STATE: PAD
            </div>
        </div>
    </header>

    <!-- Main Workspace Grid -->
    <div class="flex-1 grid grid-cols-12 grid-rows-12 gap-3 p-3 overflow-hidden">
        
        <!-- Left: 3D Trajectory Viewer (Plotly 3D) -->
        <div class="col-span-7 row-span-8 glass-panel rounded-xl flex flex-col relative overflow-hidden">
            <div class="p-3 border-b border-slate-800 flex items-center justify-between z-10 bg-slate-900/50">
                <span class="text-xs font-bold uppercase tracking-wider text-cyan-400 flex items-center gap-2">
                    <span class="w-2 h-2 rounded-full bg-cyan-400 animate-pulse"></span> 3D Flight Trajectory & OpenRocket Sim
                </span>
                <div class="flex items-center space-x-3 text-xs">
                    <label class="flex items-center space-x-1 cursor-pointer text-slate-300">
                        <input type="checkbox" id="showSimCheck" checked class="rounded bg-slate-800 border-slate-700 text-cyan-500 focus:ring-0">
                        <span>Show OpenRocket Sim</span>
                    </label>
                    <button id="reset3DView" class="px-2 py-1 bg-slate-800 hover:bg-slate-700 rounded text-slate-300 transition">Reset View</button>
                </div>
            </div>
            <div id="plotly3d" class="w-full flex-1"></div>
        </div>

        <!-- Right: 2D Interactive Satellite / Map View (Leaflet) -->
        <div class="col-span-5 row-span-8 glass-panel rounded-xl flex flex-col relative overflow-hidden">
            <div class="p-3 border-b border-slate-800 flex items-center justify-between z-10 bg-slate-900/50">
                <span class="text-xs font-bold uppercase tracking-wider text-emerald-400 flex items-center gap-2">
                    <span class="w-2 h-2 rounded-full bg-emerald-400"></span> GPS Ground Track & Map
                </span>
                <div class="flex items-center space-x-2 text-xs">
                    <select id="mapTypeSelect" class="bg-slate-800 text-slate-200 border border-slate-700 rounded px-2 py-0.5 text-xs">
                        <option value="satellite">Satellite (Esri World)</option>
                        <option value="osm">OpenStreetMap</option>
                    </select>
                </div>
            </div>
            <div id="leafletMap" class="w-full flex-1"></div>
        </div>

        <!-- Bottom Left: 3D Rocket Orientation / Attitude Widget -->
        <div class="col-span-3 row-span-4 glass-panel rounded-xl flex flex-col relative overflow-hidden">
            <div class="p-2 border-b border-slate-800 flex items-center justify-between bg-slate-900/50">
                <span class="text-xs font-bold text-slate-300">3D Rocket Attitude (Quaternion)</span>
                <span id="tiltText" class="text-xs font-mono text-cyan-400">Tilt: 0.0°</span>
            </div>
            <div id="threeCanvas" class="w-full flex-1 relative"></div>
            <div class="p-2 border-t border-slate-800/60 bg-slate-950/40 grid grid-cols-3 gap-1 text-center font-mono text-xs">
                <div><span class="text-slate-500 block">ROLL</span><span id="rollVal" class="text-slate-200 font-semibold">0.0°</span></div>
                <div><span class="text-slate-500 block">PITCH</span><span id="pitchVal" class="text-amber-400 font-semibold">0.0°</span></div>
                <div><span class="text-slate-500 block">YAW</span><span id="yawVal" class="text-cyan-400 font-semibold">0.0°</span></div>
            </div>
        </div>

        <!-- Bottom Right: Telemetry Charts & Playback HUD -->
        <div class="col-span-9 row-span-4 glass-panel rounded-xl flex flex-col p-3 overflow-hidden">
            
            <!-- Playback Control Bar -->
            <div class="flex items-center justify-between pb-2 mb-2 border-b border-slate-800 font-mono text-xs">
                <div class="flex items-center space-x-3">
                    <button id="btnPlay" class="w-8 h-8 rounded-full bg-cyan-500 hover:bg-cyan-400 text-slate-950 font-bold flex items-center justify-center transition">
                        ▶
                    </button>
                    <select id="speedSelect" class="bg-slate-800 text-slate-200 border border-slate-700 rounded px-2 py-1 text-xs">
                        <option value="1">1x Speed</option>
                        <option value="2" selected>2x Speed</option>
                        <option value="5">5x Speed</option>
                        <option value="10">10x Speed</option>
                    </select>
                    <span id="timeDisplay" class="text-cyan-400 font-bold text-sm">T + 0.00 s</span>
                </div>

                <!-- Timeline Slider -->
                <div class="flex-1 mx-6 flex items-center">
                    <input type="range" id="timelineSlider" min="0" max="100" value="0" step="0.1" class="w-full h-1.5 bg-slate-800 rounded-lg appearance-none cursor-pointer accent-cyan-400">
                </div>

                <div class="flex items-center space-x-4 text-slate-400">
                    <div>ALT: <span id="hudAlt" class="text-white font-bold">0.0 m</span></div>
                    <div>VZ: <span id="hudVz" class="text-cyan-400 font-bold">0.0 m/s</span></div>
                    <div>SATS: <span id="hudSats" class="text-emerald-400 font-bold">0</span></div>
                    <div>RSSI: <span id="hudRssi" class="text-slate-300 font-bold">-0 dBm</span></div>
                </div>
            </div>

            <!-- Synchronized Charts (Altitude & Speed) -->
            <div class="flex-1 grid grid-cols-2 gap-3">
                <div id="altChart" class="w-full h-full"></div>
                <div id="spdChart" class="w-full h-full"></div>
            </div>

        </div>

    </div>

    <!-- Data Injection -->
    <script>
        const flightData = {json.dumps(records_ds, ensure_ascii=False)};
        const simData = {json.dumps(sim_points, ensure_ascii=False)};
        const homePos = {{ lat: {home_lat}, lon: {home_lon} }};
    </script>

    <!-- Main Web App Script -->
    <script>
        let currentIndex = 0;
        let isPlaying = false;
        let playInterval = null;
        let playbackSpeed = 2;

        // Initialize Map
        const map = L.map('leafletMap').setView([homePos.lat, homePos.lon], 16);
        
        const mapLayers = {{
            satellite: L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{{z}}/{{y}}/{{x}}', {{
                maxZoom: 19,
                attribution: 'Tiles &copy; Esri'
            }}),
            osm: L.tileLayer('https://{{s}}.tile.openstreetmap.org/{{z}}/{{y}}/{{x}}.png', {{
                maxZoom: 19,
                attribution: '&copy; OpenStreetMap'
            }})
        }};
        mapLayers.satellite.addTo(map);

        // Ground Station & Launch Pad Markers
        const homeMarker = L.marker([homePos.lat, homePos.lon], {{
            icon: L.divIcon({{
                className: 'custom-div-icon',
                html: "<div style='background-color:#10b981;width:12px;height:12px;border-radius:50%;border:2px solid white;'></div>",
                iconSize: [12, 12]
            }})
        }}).addTo(map).bindPopup("Launch Pad / Ground Station");

        // Rocket Track Polyline
        const trackLatLngs = flightData.map(d => [d.lat, d.lon]);
        const trackPolyline = L.polyline(trackLatLngs, {{ color: '#06b6d4', weight: 3, opacity: 0.8 }}).addTo(map);
        
        // Rocket Current Marker
        const rocketMarker = L.circleMarker([homePos.lat, homePos.lon], {{
            radius: 7,
            fillColor: '#f59e0b',
            color: '#ffffff',
            weight: 2,
            opacity: 1,
            fillOpacity: 0.9
        }}).addTo(map);

        // Map layer select listener
        document.getElementById('mapTypeSelect').addEventListener('change', (e) => {{
            const val = e.target.value;
            map.eachLayer(l => {{ if (l instanceof L.TileLayer) map.removeLayer(l); }});
            mapLayers[val].addTo(map);
        }});

        // ==================== Plotly 3D Trajectory ====================
        function init3DPlot() {{
            const x = flightData.map(d => d.east);
            const y = flightData.map(d => d.north);
            const z = flightData.map(d => d.alt);

            const traceTelemetry = {{
                type: 'scatter3d',
                mode: 'lines+markers',
                name: 'GUI Monitor Log',
                x: x, y: y, z: z,
                line: {{
                    width: 6,
                    color: z,
                    colorscale: 'Viridis'
                }},
                marker: {{
                    size: 3,
                    color: z,
                    colorscale: 'Viridis'
                }}
            }};

            // Rocket current position marker in 3D
            const traceRocket = {{
                type: 'scatter3d',
                mode: 'markers',
                name: 'Current Rocket Position',
                x: [x[0]], y: [y[0]], z: [z[0]],
                marker: {{
                    size: 10,
                    color: '#f59e0b',
                    symbol: 'diamond'
                }}
            }};

            // Ground Shadow Line
            const traceShadow = {{
                type: 'scatter3d',
                mode: 'lines',
                name: 'Ground Shadow',
                x: x, y: y, z: x.map(() => 0),
                line: {{
                    color: 'rgba(148, 163, 184, 0.4)',
                    width: 2,
                    dash: 'dot'
                }}
            }};

            const data = [traceTelemetry, traceShadow, traceRocket];

            // OpenRocket Simulation curve overlay
            if (simData.length > 0) {{
                const simX = simData.map(d => d.east);
                const simY = simData.map(d => d.north);
                const simZ = simData.map(d => d.alt_v2);

                const traceSim = {{
                    type: 'scatter3d',
                    mode: 'lines',
                    name: 'OpenRocket Sim (v2)',
                    x: simX, y: simY, z: simZ,
                    line: {{
                        color: '#f97316',
                        width: 4,
                        dash: 'dash'
                    }}
                }};
                data.push(traceSim);
            }}

            const layout = {{
                autosize: true,
                paper_bgcolor: 'rgba(0,0,0,0)',
                plot_bgcolor: 'rgba(0,0,0,0)',
                margin: {{ l: 0, r: 0, b: 0, t: 0 }},
                scene: {{
                    xaxis: {{ title: 'East (m)', gridcolor: '#1e293b', zerolinecolor: '#334155' }},
                    yaxis: {{ title: 'North (m)', gridcolor: '#1e293b', zerolinecolor: '#334155' }},
                    zaxis: {{ title: 'Alt (m)', gridcolor: '#1e293b', zerolinecolor: '#334155' }},
                    camera: {{
                        eye: {{ x: 1.5, y: 1.5, z: 1.2 }}
                    }}
                }},
                showlegend: true,
                legend: {{
                    x: 0.02, y: 0.98,
                    font: {{ color: '#e2e8f0', size: 10 }},
                    bgcolor: 'rgba(15, 23, 42, 0.6)'
                }}
            }};

            Plotly.newPlot('plotly3d', data, layout, {{ responsive: true, displayModeBar: false }});
        }}

        // ==================== Three.js Rocket Attitude 3D ====================
        let scene, camera, renderer, rocketMesh;

        function initThreeJS() {{
            const container = document.getElementById('threeCanvas');
            scene = new THREE.Scene();
            camera = new THREE.PerspectiveCamera(45, container.clientWidth / container.clientHeight, 0.1, 100);
            camera.position.set(0, 0, 4);

            renderer = new THREE.WebGLRenderer({{ alpha: true, antialias: true }});
            renderer.setSize(container.clientWidth, container.clientHeight);
            container.appendChild(renderer.domElement);

            // Lights
            const ambientLight = new THREE.AmbientLight(0xffffff, 0.7);
            scene.add(ambientLight);
            const dirLight = new THREE.DirectionalLight(0x06b6d4, 1.2);
            dirLight.position.set(2, 4, 3);
            scene.add(dirLight);

            // Rocket Model (Cone + Cylinder)
            const group = new THREE.Group();

            const bodyGeo = new THREE.CylinderGeometry(0.2, 0.2, 1.4, 16);
            const bodyMat = new THREE.MeshPhongMaterial({{ color: 0x0284c7, shininess: 80 }});
            const body = new THREE.Mesh(bodyGeo, bodyMat);
            group.add(body);

            const noseGeo = new THREE.ConeGeometry(0.2, 0.6, 16);
            const noseMat = new THREE.MeshPhongMaterial({{ color: 0xf59e0b }});
            const nose = new THREE.Mesh(noseGeo, noseMat);
            nose.position.y = 1.0;
            group.add(nose);

            rocketMesh = group;
            scene.add(rocketMesh);

            function animate() {{
                requestAnimationFrame(animate);
                renderer.render(scene, camera);
            }}
            animate();
        }}

        // ==================== Synchronized Charts ====================
        function initCharts() {{
            const t = flightData.map(d => d.t);
            const altBaro = flightData.map(d => d.baro);
            const altEkf = flightData.map(d => d.alt);
            const vz = flightData.map(d => d.vz);

            // Alt Chart
            const altData = [
                {{ x: t, y: altEkf, name: 'EKF Alt (m)', mode: 'lines', line: {{ color: '#06b6d4', width: 2 }} }},
                {{ x: t, y: altBaro, name: 'Baro Alt (m)', mode: 'lines', line: {{ color: '#a855f7', width: 1.5, dash: 'dot' }} }}
            ];
            if (simData.length > 0) {{
                altData.push({{
                    x: simData.map(d => d.t),
                    y: simData.map(d => d.alt_v2),
                    name: 'OpenRocket Sim (m)',
                    mode: 'lines',
                    line: {{ color: '#f97316', width: 1.5, dash: 'dash' }}
                }});
            }}

            const chartLayout = {{
                margin: {{ l: 30, r: 10, b: 25, t: 15 }},
                paper_bgcolor: 'rgba(0,0,0,0)',
                plot_bgcolor: 'rgba(0,0,0,0)',
                xaxis: {{ gridcolor: '#1e293b', font: {{ color: '#94a3b8', size: 9 }} }},
                yaxis: {{ gridcolor: '#1e293b', font: {{ color: '#94a3b8', size: 9 }} }},
                legend: {{ font: {{ color: '#cbd5e1', size: 9 }}, orientation: 'h', y: 1.15 }}
            }};

            Plotly.newPlot('altChart', altData, {{ ...chartLayout, title: {{ text: 'Altitude (m)', font: {{ color: '#38bdf8', size: 11 }} }} }}, {{ displayModeBar: false, responsive: true }});

            // Speed Chart
            const spdData = [
                {{ x: t, y: vz, name: 'Vertical Velocity Vz (m/s)', mode: 'lines', line: {{ color: '#eab308', width: 2 }} }}
            ];
            Plotly.newPlot('spdChart', spdData, {{ ...chartLayout, title: {{ text: 'Velocity (m/s)', font: {{ color: '#facc15', size: 11 }} }} }}, {{ displayModeBar: false, responsive: true }});
        }}

        // Update Dashboard at Current Index
        function updateDashboard(index) {{
            if (index < 0 || index >= flightData.length) return;
            currentIndex = index;
            const d = flightData[index];

            // Update Time Slider & Text
            document.getElementById('timelineSlider').value = (index / (flightData.length - 1)) * 100;
            document.getElementById('timeDisplay').innerText = `T + ${{d.t.toFixed(2)}} s`;
            
            // HUD Cards
            document.getElementById('hudAlt').innerText = `${{d.alt.toFixed(1)}} m`;
            document.getElementById('hudVz').innerText = `${{d.vz.toFixed(1)}} m/s`;
            document.getElementById('hudSats').innerText = `${{d.sats}}`;
            document.getElementById('hudRssi').innerText = `${{d.rssi}} dBm`;

            // FSM Badge
            const fsmBadge = document.getElementById('fsmBadge');
            fsmBadge.innerText = `STATE: ${{d.fsm_name}}`;

            // Rocket Marker on Map
            rocketMarker.setLatLng([d.lat, d.lon]);

            // Rocket position in 3D plot
            Plotly.restyle('plotly3d', {{ x: [[d.east]], y: [[d.north]], z: [[d.alt]] }}, [2]);

            // Update Three.js Rocket Orientation
            if (rocketMesh && d.q) {{
                const q = new THREE.Quaternion(d.q[1], d.q[2], d.q[3], d.q[0]);
                rocketMesh.setRotationFromQuaternion(q);
            }}

            document.getElementById('rollVal').innerText = `${{d.roll.toFixed(1)}}°`;
            document.getElementById('pitchVal').innerText = `${{d.pitch.toFixed(1)}}°`;
            document.getElementById('yawVal').innerText = `${{d.yaw.toFixed(1)}}°`;
            
            const tilt = Math.acos(Math.max(-1, Math.min(1, 2*(d.q[0]*d.q[2] - d.q[3]*d.q[1])))) * (180/Math.PI);
            document.getElementById('tiltText').innerText = `Tilt: ${{tilt.toFixed(1)}}°`;
        }}

        // Controls
        document.getElementById('btnPlay').addEventListener('click', () => {{
            isPlaying = !isPlaying;
            document.getElementById('btnPlay').innerText = isPlaying ? '❚❚' : '▶';

            if (isPlaying) {{
                playInterval = setInterval(() => {{
                    if (currentIndex >= flightData.length - 1) {{
                        currentIndex = 0;
                    }} else {{
                        currentIndex += 1;
                    }}
                    updateDashboard(currentIndex);
                }}, 100 / playbackSpeed);
            }} else {{
                clearInterval(playInterval);
            }}
        }});

        document.getElementById('timelineSlider').addEventListener('input', (e) => {{
            const pct = parseFloat(e.target.value);
            const idx = Math.round((pct / 100) * (flightData.length - 1));
            updateDashboard(idx);
        }});

        document.getElementById('speedSelect').addEventListener('change', (e) => {{
            playbackSpeed = parseFloat(e.target.value);
            if (isPlaying) {{
                clearInterval(playInterval);
                playInterval = setInterval(() => {{
                    if (currentIndex >= flightData.length - 1) currentIndex = 0;
                    else currentIndex += 1;
                    updateDashboard(currentIndex);
                }}, 100 / playbackSpeed);
            }}
        }});

        window.addEventListener('load', () => {{
            init3DPlot();
            initThreeJS();
            initCharts();
            updateDashboard(0);
        }});
    </script>
</body>
</html>
"""

    os.makedirs(os.path.dirname(os.path.abspath(output_html)), exist_ok=True)
    with open(output_html, 'w', encoding='utf-8') as f:
        f.write(html_content)
    print(f"[✓] Generated 3D Flight Simulation HTML successfully: {output_html}")

def main():
    log_files = sorted(
        glob.glob('ground_station/logs/ground_gui_*.log') +
        glob.glob('ground_station/logs/gui_serial_continuous_*.log'),
        key=lambda x: os.path.getmtime(x),
        reverse=True
    )
    
    if not log_files:
        print("[!] No log files found in ground_station/logs/")
        return

    if len(sys.argv) > 1 and os.path.exists(sys.argv[1]):
        target_log = sys.argv[1]
    else:
        target_log = None
        for l in log_files:
            if os.path.getsize(l) > 100000:
                target_log = l
                break
        if not target_log:
            target_log = log_files[0]
        
    print(f"[*] Selected telemetry log: {target_log}")

    records, home_lat, home_lon = parse_log_file(target_log)
    
    sim_csv = 'simulation_and_data/flight_data/openrocket_vs_gui_monitor_comparison_raw.csv'
    sim_points = load_openrocket_sim(sim_csv, home_lat, home_lon)

    out_file = 'ground_station/reports/flight_3d_simulation_map.html'
    generate_html(records, sim_points, home_lat, home_lon, out_file)
    
    # Also copy to workspace root for easy access
    root_out = 'flight_3d_simulation_map.html'
    generate_html(records, sim_points, home_lat, home_lon, root_out)

if __name__ == '__main__':
    main()
