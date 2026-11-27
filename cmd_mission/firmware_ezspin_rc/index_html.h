/**
 * HTML web page with interactive virtual thumbstick, full robot control,
 * live telemetry HUD, interactive tuning drawer, and tactile direction buttons (D-Pad).
 *
 * Everything controllable from any phone browser without Serial or Bluetooth!
 */

#ifndef INDEX_HTML_H
#define INDEX_HTML_H

#include <pgmspace.h>

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
  <meta name="theme-color" content="#0d0f17">
  <meta name="mobile-web-app-capable" content="yes">
  <meta name="apple-mobile-web-app-capable" content="yes">
  <meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
  <meta name="apple-mobile-web-app-title" content="BalanceBot">
  <link rel="manifest" href="/manifest.json">
  <link rel="icon" type="image/svg+xml" href="data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 100 100'%3E%3Ccircle cx='50' cy='50' r='45' fill='%230284c7'/%3E%3Cpath d='M30 65 L50 25 L70 65 Z' fill='%23ffffff'/%3E%3Ccircle cx='50' cy='65' r='10' fill='%23ef4444'/%3E%3C/svg%3E">
  <title>BalanceBot RC Dashboard</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body {
      min-height: 100vh;
      display: flex;
      flex-direction: column;
      align-items: center;
      background: #0d0f17;
      font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, Helvetica, Arial, sans-serif;
      color: #e2e8f0;
      user-select: none;
      -webkit-user-select: none;
      padding: 0.8rem 1rem 3rem 1rem;
      overflow-x: hidden;
    }
    header {
      width: 100%;
      max-width: 420px;
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 0.7rem;
    }
    h2 {
      font-size: 1.25rem;
      font-weight: 800;
      letter-spacing: 0.5px;
      color: #38bdf8;
      display: flex;
      align-items: center;
      gap: 6px;
    }
    .badge-bar { display: flex; gap: 6px; }
    .badge {
      font-family: monospace;
      font-size: 0.75rem;
      padding: 3px 8px;
      border-radius: 8px;
      background: #1a1d2c;
      font-weight: 700;
      letter-spacing: 0.5px;
    }
    #status { color: #f87171; border: 1px solid rgba(248,113,113,0.3); }
    #status.connected { color: #4ade80; border-color: rgba(74,222,128,0.3); }
    #bal-state { color: #fbbf24; border: 1px solid rgba(251,191,36,0.3); background: rgba(251,191,36,0.1); }
    #bal-state.active { color: #4ade80; border-color: rgba(74,222,128,0.4); background: rgba(74,222,128,0.15); box-shadow: 0 0 10px rgba(74,222,128,0.2); }

    /* ACTION BUTTONS GRID */
    .actions-grid {
      width: 100%;
      max-width: 420px;
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 8px;
      margin-bottom: 0.8rem;
    }
    .btn {
      border: none;
      border-radius: 10px;
      padding: 11px 10px;
      font-size: 0.9rem;
      font-weight: 700;
      cursor: pointer;
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      gap: 2px;
      transition: transform 0.1s, opacity 0.2s, box-shadow 0.2s;
    }
    .btn:active { transform: scale(0.97); }
    .btn span.sub { font-size: 0.68rem; font-weight: 400; opacity: 0.85; }

    .btn-start {
      background: linear-gradient(135deg, #16a34a 0%, #15803d 100%);
      color: #fff;
      box-shadow: 0 4px 12px rgba(22,163,74,0.35);
    }
    .btn-stop {
      background: linear-gradient(135deg, #dc2626 0%, #b91c1c 100%);
      color: #fff;
      box-shadow: 0 4px 12px rgba(220,38,38,0.35);
    }
    .btn-cal {
      grid-column: span 2;
      background: linear-gradient(135deg, #0284c7 0%, #0369a1 100%);
      color: #fff;
      box-shadow: 0 4px 12px rgba(2,132,199,0.3);
      padding: 9px;
    }
    .btn-cal:disabled { opacity: 0.5; cursor: not-allowed; }

    /* DRIVE CONTROLLER CARD */
    .drive-card {
      width: 100%;
      max-width: 420px;
      background: #141724;
      border: 1px solid #23273a;
      border-radius: 14px;
      padding: 12px 14px;
      display: flex;
      flex-direction: column;
      align-items: center;
      box-shadow: 0 8px 24px rgba(0,0,0,0.4);
    }

    /* TABS (JOYSTICK vs BUTTONS) */
    .mode-tabs {
      width: 100%;
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 6px;
      background: #0d0f17;
      padding: 4px;
      border-radius: 10px;
      margin-bottom: 10px;
    }
    .tab-btn {
      background: transparent;
      border: none;
      color: #94a3b8;
      font-size: 0.85rem;
      font-weight: 700;
      padding: 8px;
      border-radius: 8px;
      cursor: pointer;
      transition: all 0.2s;
    }
    .tab-btn.active {
      background: #1e2438;
      color: #38bdf8;
      box-shadow: 0 2px 8px rgba(0,0,0,0.3);
    }

    /* SPEED PROFILE BAR */
    .speed-bar {
      width: 100%;
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 6px;
      margin-bottom: 12px;
      background: #10131e;
      padding: 4px 8px;
      border-radius: 8px;
      border: 1px solid #1c2033;
    }
    .speed-label {
      font-size: 0.72rem;
      font-weight: 700;
      color: #64748b;
      text-transform: uppercase;
    }
    .speed-btn {
      flex: 1;
      background: transparent;
      border: 1px solid transparent;
      color: #94a3b8;
      font-size: 0.75rem;
      font-weight: 700;
      padding: 5px 2px;
      border-radius: 6px;
      cursor: pointer;
      transition: all 0.15s;
    }
    .speed-btn.active {
      background: #0284c7;
      color: #fff;
      box-shadow: 0 2px 6px rgba(2,132,199,0.35);
    }

    /* JOYSTICK PANE */
    #pane-stick {
      display: flex;
      flex-direction: column;
      align-items: center;
      margin-top: 4px;
    }
    #stick-zone {
      position: relative;
      width: 220px;
      height: 220px;
      border-radius: 50%;
      border: 3px solid #23273a;
      background: radial-gradient(circle, #1a1e2e 0%, #0f121d 100%);
      touch-action: none;
      box-shadow: inset 0 2px 8px rgba(0,0,0,0.7), 0 8px 24px rgba(0,0,0,0.5);
    }
    #stick-zone:active { border-color: #38bdf8; }
    #knob {
      position: absolute;
      width: 72px;
      height: 72px;
      border-radius: 50%;
      border: 2px solid #fff;
      background: linear-gradient(135deg, #ef4444 0%, #dc2626 100%);
      top: 50%;
      left: 50%;
      transform: translate(-50%, -50%);
      pointer-events: none;
      box-shadow: 0 4px 14px rgba(239,68,68,0.6);
      transition: background 0.2s;
    }

    /* DIRECTIONAL BUTTONS (D-PAD) PANE */
    #pane-dpad {
      display: none;
      width: 100%;
      margin: 8px 0;
    }
    .dpad-grid {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      grid-template-rows: repeat(3, 72px);
      gap: 8px;
      width: 100%;
      max-width: 270px;
      margin: 0 auto;
    }
    .dpad-btn {
      border: 1px solid #2d334d;
      border-radius: 12px;
      background: linear-gradient(145deg, #1c2033 0%, #131726 100%);
      color: #f1f5f9;
      cursor: pointer;
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      gap: 2px;
      box-shadow: 0 4px 10px rgba(0,0,0,0.4);
      touch-action: none;
      transition: all 0.1s;
      outline: none;
    }
    .dpad-btn:active, .dpad-btn.pressed {
      background: linear-gradient(145deg, #0284c7 0%, #0369a1 100%);
      color: #fff;
      box-shadow: 0 0 16px rgba(56,189,248,0.5);
      border-color: #38bdf8;
      transform: scale(0.95);
    }
    .dpad-btn .dpad-icon { font-size: 1.5rem; line-height: 1; }
    .dpad-btn .dpad-text { font-size: 0.65rem; font-weight: 700; letter-spacing: 0.5px; opacity: 0.85; }

    .dpad-stop {
      background: linear-gradient(145deg, #371b22 0%, #221217 100%);
      border-color: #5c202a;
      color: #f87171;
    }
    .dpad-stop:active, .dpad-stop.pressed {
      background: #dc2626;
      color: #fff;
      box-shadow: 0 0 16px rgba(220,38,38,0.6);
      border-color: #f87171;
    }

    #cmd-readout {
      margin-top: 8px;
      font-family: monospace;
      font-size: 0.85rem;
      color: #94a3b8;
    }

    /* TELEMETRY HUD */
    .hud-card {
      width: 100%;
      max-width: 420px;
      background: #141724;
      border: 1px solid #23273a;
      border-radius: 12px;
      padding: 10px 14px;
      margin-top: 0.6rem;
    }
    .hud-title {
      font-size: 0.72rem;
      font-weight: 700;
      color: #64748b;
      text-transform: uppercase;
      letter-spacing: 0.5px;
      margin-bottom: 6px;
    }
    .hud-grid {
      display: grid;
      grid-template-columns: repeat(4, 1fr);
      gap: 6px;
    }
    .hud-item {
      background: #0d0f17;
      border-radius: 8px;
      padding: 6px 4px;
      text-align: center;
    }
    .hud-label {
      font-size: 0.65rem;
      color: #94a3b8;
      margin-bottom: 2px;
    }
    .hud-val {
      font-family: monospace;
      font-size: 0.95rem;
      font-weight: 700;
      color: #f1f5f9;
    }

    /* TUNING DRAWER (COLLAPSIBLE) */
    .drawer {
      width: 100%;
      max-width: 420px;
      background: #141724;
      border: 1px solid #23273a;
      border-radius: 12px;
      margin-top: 0.8rem;
      overflow: hidden;
    }
    .drawer-header {
      padding: 12px 14px;
      background: #191d2d;
      display: flex;
      justify-content: space-between;
      align-items: center;
      cursor: pointer;
      font-weight: 700;
      font-size: 0.88rem;
      color: #38bdf8;
    }
    .drawer-content {
      padding: 14px;
      display: none;
      flex-direction: column;
      gap: 14px;
    }
    .drawer.open .drawer-content { display: flex; }
    .drawer-toggle-icon { transition: transform 0.2s; }
    .drawer.open .drawer-toggle-icon { transform: rotate(180deg); }

    /* TUNING CONTROLS */
    .control-row {
      display: flex;
      flex-direction: column;
      gap: 4px;
    }
    .control-top {
      display: flex;
      justify-content: space-between;
      font-size: 0.8rem;
      color: #cbd5e1;
    }
    .control-val { font-family: monospace; font-weight: 700; color: #38bdf8; }
    input[type=range] {
      width: 100%;
      height: 6px;
      border-radius: 3px;
      background: #23273a;
      outline: none;
      accent-color: #38bdf8;
    }
    .nudge-buttons {
      display: flex;
      gap: 6px;
      margin-top: 4px;
    }
    .nudge-btn {
      flex: 1;
      padding: 6px 0;
      background: #1e2438;
      border: 1px solid #2d334d;
      border-radius: 6px;
      color: #cbd5e1;
      font-family: monospace;
      font-size: 0.8rem;
      font-weight: 600;
      cursor: pointer;
    }
    .nudge-btn:active { background: #38bdf8; color: #000; }
    .btn-save-flash {
      background: #232a3d;
      color: #e2e8f0;
      border: 1px solid #3b425b;
      border-radius: 8px;
      padding: 8px;
      font-size: 0.8rem;
      font-weight: 700;
      cursor: pointer;
      margin-top: 4px;
    }
    .btn-save-flash:active { background: #38bdf8; color: #000; }

    /* TOAST NOTIFICATION */
    #toast {
      position: fixed;
      bottom: 20px;
      background: #1e293b;
      color: #38bdf8;
      padding: 10px 18px;
      border-radius: 20px;
      font-size: 0.85rem;
      font-weight: 600;
      box-shadow: 0 8px 24px rgba(0,0,0,0.6);
      border: 1px solid #38bdf8;
      opacity: 0;
      transform: translateY(20px);
      transition: all 0.3s;
      pointer-events: none;
      z-index: 100;
    }
    #toast.show { opacity: 1; transform: translateY(0); }
    /* MODAL POPUP */
    .modal-backdrop {
      position: fixed;
      top: 0; left: 0; right: 0; bottom: 0;
      background: rgba(0,0,0,0.75);
      backdrop-filter: blur(4px);
      display: none;
      align-items: center;
      justify-content: center;
      z-index: 200;
      padding: 1.5rem;
    }
    .modal-backdrop.show { display: flex; }
    .modal-box {
      background: #191c2b;
      border: 1px solid #38bdf8;
      border-radius: 16px;
      padding: 20px;
      max-width: 340px;
      width: 100%;
      text-align: center;
      box-shadow: 0 16px 36px rgba(0,0,0,0.8);
    }
    .modal-box h3 { color: #38bdf8; margin-bottom: 12px; font-size: 1.15rem; }
    .modal-box ol { text-align: left; margin: 12px 0 16px 20px; color: #cbd5e1; font-size: 0.9rem; line-height: 1.6; }
    .modal-box ol li b { color: #fff; }
    .btn-modal-close {
      background: #0284c7;
      color: #fff;
      border: none;
      border-radius: 8px;
      padding: 10px 24px;
      font-weight: 700;
      cursor: pointer;
      font-size: 0.9rem;
    }
  </style>
</head>
<body>

  <header>
    <h2>🤖 BalanceBot RC</h2>
    <div class="badge-bar">
      <button id="btn-install" class="badge" style="background:#0284c7; color:#fff; border:none; cursor:pointer;" onclick="installPWA()">📲 Add App</button>
      <div id="status" class="badge">OFFLINE</div>
      <div id="bal-state" class="badge">STANDBY</div>
    </div>
  </header>

  <!-- INSTALL APP HELP MODAL -->
  <div id="install-modal" class="modal-backdrop" onclick="closeInstallHelp(event)">
    <div class="modal-box" onclick="event.stopPropagation()">
      <h3>📱 Add to Home Screen</h3>
      <p style="font-size:0.85rem; color:#94a3b8;">Use BalanceBot in full-screen mode like a native Android app:</p>
      <ol>
        <li>Tap the <b>three dots (⋮)</b> in the top-right corner of Chrome.</li>
        <li>Tap <b>"Add to Home screen"</b> (or <b>"Install app"</b>).</li>
        <li>Tap <b>"Add"</b>.</li>
      </ol>
      <p style="font-size:0.75rem; color:#64748b; margin-bottom:14px;">The app icon will appear on your phone's home screen with no URL bar!</p>
      <button class="btn-modal-close" onclick="closeInstallHelp()">Got it!</button>
    </div>
  </div>

  <!-- QUICK ACTION BUTTONS -->
  <div class="actions-grid">
    <button class="btn btn-start" onclick="sendCmd('enable')">
      ▶ START BALANCING
      <span class="sub">Enable RL Motors</span>
    </button>
    <button class="btn btn-stop" onclick="sendCmd('disable')">
      ⏹ STOP MOTORS
      <span class="sub">Safe Standby Cutoff</span>
    </button>
    <button id="btn-cal" class="btn btn-cal" onclick="sendCalibrate()">
      🎯 CALIBRATE UPRIGHT ZERO
      <span class="sub">Hold robot upright & tap (Auto-Starts & Saves)</span>
    </button>
  </div>

  <!-- DRIVE CONTROLLER CARD -->
  <div class="drive-card">

    <!-- MODE TABS (JOYSTICK vs BUTTONS) -->
    <div class="mode-tabs">
      <button id="tab-stick" class="tab-btn active" onclick="switchDriveMode('stick')">🕹️ Virtual Joystick</button>
      <button id="tab-dpad" class="tab-btn" onclick="switchDriveMode('dpad')">🎮 Direction Buttons</button>
    </div>

    <!-- SPEED PROFILE BAR -->
    <div class="speed-bar">
      <span class="speed-label">Speed:</span>
      <button class="speed-btn" onclick="setSpeed(0.40, this)">🐢 Slow (40%)</button>
      <button class="speed-btn active" onclick="setSpeed(0.70, this)">🚶 Normal (70%)</button>
      <button class="speed-btn" onclick="setSpeed(1.00, this)">🏎️ Fast (100%)</button>
    </div>

    <!-- 1. VIRTUAL JOYSTICK PANE -->
    <div id="pane-stick">
      <div id="stick-zone">
        <div id="knob"></div>
      </div>
    </div>

    <!-- 2. DIRECTIONAL BUTTONS (D-PAD) PANE -->
    <div id="pane-dpad">
      <div class="dpad-grid">
        <div></div>
        <button id="dpad-fwd" class="dpad-btn" 
                onpointerdown="pressDir('fwd', event)" 
                onpointerup="releaseDir('fwd', event)" 
                onpointercancel="releaseDir('fwd', event)">
          <span class="dpad-icon">▲</span>
          <span class="dpad-text">FORWARD</span>
        </button>
        <div></div>

        <button id="dpad-left" class="dpad-btn" 
                onpointerdown="pressDir('left', event)" 
                onpointerup="releaseDir('left', event)" 
                onpointercancel="releaseDir('left', event)">
          <span class="dpad-icon">◀</span>
          <span class="dpad-text">LEFT</span>
        </button>

        <button id="dpad-stop" class="dpad-btn dpad-stop" 
                onclick="emergencyBrake()">
          <span class="dpad-icon">■</span>
          <span class="dpad-text">STOP</span>
        </button>

        <button id="dpad-right" class="dpad-btn" 
                onpointerdown="pressDir('right', event)" 
                onpointerup="releaseDir('right', event)" 
                onpointercancel="releaseDir('right', event)">
          <span class="dpad-icon">▶</span>
          <span class="dpad-text">RIGHT</span>
        </button>

        <div></div>
        <button id="dpad-bwd" class="dpad-btn" 
                onpointerdown="pressDir('bwd', event)" 
                onpointerup="releaseDir('bwd', event)" 
                onpointercancel="releaseDir('bwd', event)">
          <span class="dpad-icon">▼</span>
          <span class="dpad-text">BACKWARD</span>
        </button>
        <div></div>
      </div>
    </div>

    <div id="cmd-readout">Cmd: Vel: 0.00 | Yaw: 0.00</div>
  </div>

  <!-- LIVE TELEMETRY HUD -->
  <div class="hud-card">
    <div class="hud-title">⚡ Live Robot Telemetry</div>
    <div class="hud-grid">
      <div class="hud-item">
        <div class="hud-label">Tilt</div>
        <div id="hud-tilt" class="hud-val">0.0°</div>
      </div>
      <div class="hud-item">
        <div class="hud-label">Gyro Rate</div>
        <div id="hud-rate" class="hud-val">0.0°/s</div>
      </div>
      <div class="hud-item">
        <div class="hud-label">Wheel L</div>
        <div id="hud-wl" class="hud-val">0.0</div>
      </div>
      <div class="hud-item">
        <div class="hud-label">Wheel R</div>
        <div id="hud-wr" class="hud-val">0.0</div>
      </div>
    </div>
  </div>

  <!-- LIVE TUNING DRAWER -->
  <div id="tuning-drawer" class="drawer">
    <div class="drawer-header" onclick="toggleDrawer()">
      <span>⚙️ Real-Time Tuning & Trim Settings</span>
      <span class="drawer-toggle-icon">▼</span>
    </div>
    <div class="drawer-content">

      <!-- PITCH ZERO TRIM NUDGE -->
      <div class="control-row">
        <div class="control-top">
          <span>Pitch Zero Trim</span>
          <span id="val-trim" class="control-val">0.00°</span>
        </div>
        <div class="nudge-buttons">
          <button class="nudge-btn" onclick="nudgeTrim(-0.20)">-0.20°</button>
          <button class="nudge-btn" onclick="nudgeTrim(-0.05)">-0.05°</button>
          <button class="nudge-btn" onclick="nudgeTrim(+0.05)">+0.05°</button>
          <button class="nudge-btn" onclick="nudgeTrim(+0.20)">+0.20°</button>
        </div>
        <button class="btn-save-flash" onclick="sendCmd('save_trim')">💾 Save Trim to Flash Memory</button>
      </div>

      <!-- POWER SCALE -->
      <div class="control-row">
        <div class="control-top">
          <span>Motor Power Scale</span>
          <span id="val-pwr" class="control-val">60%</span>
        </div>
        <input type="range" id="slider-pwr" min="0.20" max="1.00" step="0.05" value="0.60" oninput="updateParam('set_pwr', this.value, 'val-pwr', (v) => Math.round(v*100)+'%')">
      </div>

      <!-- POSITION HOLD STIFFNESS -->
      <div class="control-row">
        <div class="control-top">
          <span>Zero-Drift Hold (vel_i)</span>
          <span id="val-vi" class="control-val">0.010</span>
        </div>
        <input type="range" id="slider-vi" min="0.000" max="0.030" step="0.002" value="0.010" oninput="updateParam('set_vi', this.value, 'val-vi', (v) => parseFloat(v).toFixed(3))">
      </div>

      <!-- VELOCITY DAMPING BRAKE -->
      <div class="control-row">
        <div class="control-top">
          <span>Damping Brake (vel_p)</span>
          <span id="val-vp" class="control-val">0.005</span>
        </div>
        <input type="range" id="slider-vp" min="0.000" max="0.020" step="0.001" value="0.005" oninput="updateParam('set_vp', this.value, 'val-vp', (v) => parseFloat(v).toFixed(3))">
      </div>

      <!-- ACTION SMOOTHING FILTER -->
      <div class="control-row">
        <div class="control-top">
          <span>Jitter Filter (action_lpf)</span>
          <span id="val-lpf" class="control-val">0.65</span>
        </div>
        <input type="range" id="slider-lpf" min="0.20" max="0.95" step="0.05" value="0.65" oninput="updateParam('set_lpf', this.value, 'val-lpf', (v) => parseFloat(v).toFixed(2))">
      </div>

    </div>
  </div>

  <div id="toast">Notice</div>

<script>
  // DOM Elements
  const statusEl   = document.getElementById('status');
  const balStateEl = document.getElementById('bal-state');
  const btnCal     = document.getElementById('btn-cal');
  const cmdReadout = document.getElementById('cmd-readout');
  const toastEl    = document.getElementById('toast');

  // Panes
  const paneStick = document.getElementById('pane-stick');
  const paneDpad  = document.getElementById('pane-dpad');
  const tabStick  = document.getElementById('tab-stick');
  const tabDpad   = document.getElementById('tab-dpad');

  // HUD Elements
  const hudTilt = document.getElementById('hud-tilt');
  const hudRate = document.getElementById('hud-rate');
  const hudWl   = document.getElementById('hud-wl');
  const hudWr   = document.getElementById('hud-wr');

  // Tuning Value Elements
  const valTrim = document.getElementById('val-trim');
  const valPwr  = document.getElementById('val-pwr');
  const valVi   = document.getElementById('val-vi');
  const valVp   = document.getElementById('val-vp');
  const valLpf  = document.getElementById('val-lpf');

  // Joystick Constants
  const zone   = document.getElementById('stick-zone');
  const knob   = document.getElementById('knob');
  const ZONE_R = 110;
  const KNOB_R = 36;
  const MAX_R  = ZONE_R - KNOB_R;

  // Command State with Smooth Interpolation
  let targetVel = 0.0, targetYaw = 0.0;
  let smoothVel = 0.0, smoothYaw = 0.0;
  let speedMultiplier = 0.70; // Default: Normal 70%

  let stickActive = false;
  let sendInterval = null;
  let ws = null;
  let currentTrimDeg = 0.0;

  // Active D-Pad button state tracker
  const dpadState = { fwd: false, bwd: false, left: false, right: false };

  function showToast(text, duration = 2500) {
    toastEl.textContent = text;
    toastEl.classList.add('show');
    setTimeout(() => toastEl.classList.remove('show'), duration);
  }

  function toggleDrawer() {
    document.getElementById('tuning-drawer').classList.toggle('open');
  }

  function setBalancingUI(isActive) {
    if (isActive) {
      balStateEl.textContent = 'ACTIVE';
      balStateEl.classList.add('active');
    } else {
      balStateEl.textContent = 'STANDBY';
      balStateEl.classList.remove('active');
    }
  }

  // Switch between Joystick and D-Pad Button Mode
  function switchDriveMode(mode) {
    emergencyBrake();
    if (mode === 'stick') {
      paneStick.style.display = 'flex';
      paneDpad.style.display  = 'none';
      tabStick.classList.add('active');
      tabDpad.classList.remove('active');
    } else {
      paneStick.style.display = 'none';
      paneDpad.style.display  = 'block';
      tabStick.classList.remove('active');
      tabDpad.classList.add('active');
    }
  }

  // Speed Profile Selection
  function setSpeed(scale, btn) {
    speedMultiplier = scale;
    document.querySelectorAll('.speed-btn').forEach(b => b.classList.remove('active'));
    btn.classList.add('active');
    showToast(`Speed profile: ${Math.round(scale * 100)}%`);
  }

  // D-Pad Direction Button Handling
  function pressDir(dir, e) {
    if (e) {
      e.preventDefault();
      try { e.target.setPointerCapture(e.pointerId); } catch(err) {}
    }
    dpadState[dir] = true;
    updateDpadCommands();
    const btn = document.getElementById('dpad-' + dir);
    if (btn) btn.classList.add('pressed');
  }

  function releaseDir(dir, e) {
    if (e) {
      e.preventDefault();
      try { e.target.releasePointerCapture(e.pointerId); } catch(err) {}
    }
    dpadState[dir] = false;
    updateDpadCommands();
    const btn = document.getElementById('dpad-' + dir);
    if (btn) btn.classList.remove('pressed');
  }

  function updateDpadCommands() {
    let v = 0.0;
    let y = 0.0;

    if (dpadState.fwd) v += 1.0;
    if (dpadState.bwd) v -= 1.0;
    if (dpadState.right) y += 0.8;
    if (dpadState.left)  y -= 0.8;

    targetVel = v * speedMultiplier;
    targetYaw = y * speedMultiplier;
  }

  function emergencyBrake() {
    targetVel = 0.0;
    targetYaw = 0.0;
    smoothVel = 0.0;
    smoothYaw = 0.0;
    dpadState.fwd = dpadState.bwd = dpadState.left = dpadState.right = false;
    document.querySelectorAll('.dpad-btn').forEach(b => b.classList.remove('pressed'));
    releaseJoystick();
    updateDisplay();
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ vel: 0.0, yaw: 0.0 }));
    }
  }

  function connect() {
    ws = new WebSocket('ws://' + location.host + '/ws');

    ws.onopen = () => {
      statusEl.textContent = 'ONLINE';
      statusEl.classList.add('connected');
      sendInterval = setInterval(sendDriveCmd, 50); // 20 Hz loop
      showToast('Connected to BalanceBot');
    };

    ws.onclose = ws.onerror = () => {
      statusEl.textContent = 'OFFLINE';
      statusEl.classList.remove('connected');
      clearInterval(sendInterval);
      emergencyBrake();
      setTimeout(connect, 1000);
    };

    ws.onmessage = (event) => {
      try {
        const data = JSON.parse(event.data);

        // 1. Initial status handshake
        if (data.msg === "status") {
          setBalancingUI(data.balancing);
          if (data.trim_deg !== undefined) {
            currentTrimDeg = data.trim_deg;
            valTrim.textContent = currentTrimDeg.toFixed(2) + '°';
          }
        }
        // 2. Telemetry stream at 10 Hz
        else if (data.t === "telem") {
          setBalancingUI(data.bal);
          hudTilt.textContent = (data.tilt >= 0 ? '+' : '') + data.tilt.toFixed(1) + '°';
          hudRate.textContent = data.rate.toFixed(1) + '°/s';
          hudWl.textContent   = data.wl.toFixed(1);
          hudWr.textContent   = data.wr.toFixed(1);
          currentTrimDeg      = data.trim;
          valTrim.textContent = currentTrimDeg.toFixed(2) + '°';

          // Sync sliders if not being touched
          if (!activeSlider) {
            document.getElementById('slider-pwr').value = data.pwr;
            valPwr.textContent = Math.round(data.pwr * 100) + '%';
            document.getElementById('slider-vi').value = data.vi;
            valVi.textContent  = data.vi.toFixed(3);
            document.getElementById('slider-vp').value = data.vp;
            valVp.textContent  = data.vp.toFixed(3);
            document.getElementById('slider-lpf').value = data.lpf;
            valLpf.textContent = data.lpf.toFixed(2);
          }
        }
        // 3. Calibration completion notification
        else if (data.msg === "cal_done") {
          btnCal.disabled = false;
          setBalancingUI(data.balancing);
          if (data.balancing) {
            currentTrimDeg = data.trim_deg;
            valTrim.textContent = currentTrimDeg.toFixed(2) + '°';
            showToast('Calibrated to ' + data.trim_deg.toFixed(2) + '° — Balancing Active!');
          } else {
            showToast('Calibration timed out — Hold upright & retry');
          }
        }
        // 4. General server toast notification
        else if (data.t === "notify") {
          showToast(data.msg);
        }
      } catch(e) {}
    };
  }

  // Smooth Drive Command Streaming at 20 Hz
  function sendDriveCmd() {
    // Soft exponential smoothing in JS (0.35 rate = smooth interpolation over ~100ms)
    smoothVel += (targetVel - smoothVel) * 0.35;
    smoothYaw += (targetYaw - smoothYaw) * 0.35;

    // Zero cutoff to avoid micro-creeping
    if (Math.abs(smoothVel) < 0.005 && targetVel === 0.0) smoothVel = 0.0;
    if (Math.abs(smoothYaw) < 0.005 && targetYaw === 0.0) smoothYaw = 0.0;

    updateDisplay();

    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ 
        vel: parseFloat(smoothVel.toFixed(3)), 
        yaw: parseFloat(smoothYaw.toFixed(3)) 
      }));
    }
  }

  // Discrete Control Commands
  function sendCmd(commandName) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: commandName }));
      if (commandName === 'enable')  showToast('Balancing Started');
      if (commandName === 'disable') { emergencyBrake(); showToast('Motors Disabled (Standby)'); }
      if (commandName === 'save_trim') showToast('Saved trim to Flash');
    }
  }

  function sendCalibrate() {
    if (ws && ws.readyState === WebSocket.OPEN) {
      btnCal.disabled = true;
      emergencyBrake();
      showToast('Sampling 100 readings... Hold upright!', 3500);
      ws.send(JSON.stringify({ cmd: "calibrate" }));
    }
  }

  function nudgeTrim(delta) {
    currentTrimDeg += delta;
    valTrim.textContent = currentTrimDeg.toFixed(2) + '°';
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: "nudge_trim", val: delta }));
    }
  }

  let activeSlider = false;
  function updateParam(cmdName, value, labelId, formatFn) {
    activeSlider = true;
    document.getElementById(labelId).textContent = formatFn(value);
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ cmd: cmdName, val: parseFloat(value) }));
    }
    setTimeout(() => { activeSlider = false; }, 400);
  }

  // Virtual Joystick Geometry & Expo Processing
  function zoneCenter() {
    const r = zone.getBoundingClientRect();
    return { x: r.left + ZONE_R, y: r.top + ZONE_R };
  }

  function updateKnob(clientX, clientY) {
    const c = zoneCenter();
    let dx = clientX - c.x;
    let dy = clientY - c.y;
    const dist = Math.sqrt(dx * dx + dy * dy);
    if (dist > MAX_R) {
      dx = (dx / dist) * MAX_R;
      dy = (dy / dist) * MAX_R;
    }
    knob.style.transform = `translate(calc(-50% + ${dx}px), calc(-50% + ${dy}px))`;

    // Normalized raw inputs [-1.0, 1.0]
    let rawYaw = dx / MAX_R;
    let rawVel = -dy / MAX_R; // Forward positive

    // Apply 5% deadzone
    const DEADZONE = 0.05;
    let normDist = dist / MAX_R;
    if (normDist < DEADZONE) {
      targetVel = 0.0;
      targetYaw = 0.0;
    } else {
      // Exponential curve for soft center and smooth progression
      let curveFactor = Math.pow((normDist - DEADZONE) / (1.0 - DEADZONE), 1.35);
      let angle = Math.atan2(-dy, dx);
      targetVel = Math.sin(angle) * curveFactor * speedMultiplier;
      targetYaw = Math.cos(angle) * curveFactor * speedMultiplier * 0.85;
    }
  }

  function updateDisplay() {
    cmdReadout.textContent = `Cmd: Vel: ${smoothVel.toFixed(2)} | Yaw: ${smoothYaw.toFixed(2)}`;
  }

  function releaseJoystick() {
    if (!stickActive) return;
    stickActive = false;
    knob.style.transform = 'translate(-50%, -50%)';
    targetVel = 0.0;
    targetYaw = 0.0;
  }

  zone.addEventListener('mousedown', e => { stickActive = true; updateKnob(e.clientX, e.clientY); });
  window.addEventListener('mousemove', e => { if (stickActive) updateKnob(e.clientX, e.clientY); });
  window.addEventListener('mouseup', releaseJoystick);

  zone.addEventListener('touchstart', e => {
    e.preventDefault();
    stickActive = true;
    updateKnob(e.touches[0].clientX, e.touches[0].clientY);
  }, { passive: false });

  window.addEventListener('touchmove', e => {
    if (stickActive) updateKnob(e.touches[0].clientX, e.touches[0].clientY);
  }, { passive: false });

  window.addEventListener('touchend', releaseJoystick);

  // PWA Install Prompt Handler
  let deferredPrompt = null;
  window.addEventListener('beforeinstallprompt', (e) => {
    e.preventDefault();
    deferredPrompt = e;
    const btn = document.getElementById('btn-install');
    if (btn) btn.style.display = 'block';
  });

  function installPWA() {
    if (deferredPrompt) {
      deferredPrompt.prompt();
      deferredPrompt.userChoice.then((choiceResult) => {
        if (choiceResult.outcome === 'accepted') {
          showToast('Installing BalanceBot App...');
        }
        deferredPrompt = null;
      });
    } else {
      document.getElementById('install-modal').classList.add('show');
    }
  }

  function closeInstallHelp(e) {
    if (e && e.target && e.target.id !== 'install-modal' && e.target.tagName !== 'BUTTON') return;
    document.getElementById('install-modal').classList.remove('show');
  }

  connect();
</script>
</body>
</html>
)rawliteral";

#endif // INDEX_HTML_H
