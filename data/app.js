/* LuminaGrowX UI – gemeinsame Basis aller Seiten.
   Enthält: App-Rahmen (Kopf/Navigation/Fuß), Live-Status per WebSocket,
   API-Helfer, Toasts, Dialoge, Validierung, Änderungs-Tracking, Formatierung,
   Mini-Diagramm. Bewusst ohne Framework (klein, schnell, offline-fähig). */
'use strict';
(function () {
  const W = window, D = document;
  const L = (W.LGX = {});
  const $ = (L.$ = (s, r) => (r || D).querySelector(s));
  const $$ = (L.$$ = (s, r) => Array.from((r || D).querySelectorAll(s)));
  const byId = (L.id = (id) => D.getElementById(id));

  // Entwicklung: Seite lokal (file://) öffnen und Gerät per
  // localStorage.lgxHost = '192.168.x.y' ansprechen.
  let BASE = '';
  try { if (location.protocol === 'file:' && localStorage.lgxHost) BASE = 'http://' + localStorage.lgxHost; } catch (e) { /* privat */ }
  L.base = BASE;

  /* ── Icons (Sprite, einmalig ins DOM) ───────────────────────────── */
  const IC = {
    home: '<path d="m3 10 9-7 9 7v10a1 1 0 0 1-1 1h-5v-6H9v6H4a1 1 0 0 1-1-1z"/>',
    gear: '<path d="M12.22 2h-.44a2 2 0 0 0-2 2v.18a2 2 0 0 1-1 1.73l-.43.25a2 2 0 0 1-2 0l-.15-.08a2 2 0 0 0-2.73.73l-.22.38a2 2 0 0 0 .73 2.73l.15.1a2 2 0 0 1 1 1.72v.51a2 2 0 0 1-1 1.74l-.15.09a2 2 0 0 0-.73 2.73l.22.38a2 2 0 0 0 2.73.73l.15-.08a2 2 0 0 1 2 0l.43.25a2 2 0 0 1 1 1.73V20a2 2 0 0 0 2 2h.44a2 2 0 0 0 2-2v-.18a2 2 0 0 1 1-1.73l.43-.25a2 2 0 0 1 2 0l.15.08a2 2 0 0 0 2.73-.73l.22-.39a2 2 0 0 0-.73-2.73l-.15-.08a2 2 0 0 1-1-1.74v-.5a2 2 0 0 1 1-1.74l.15-.09a2 2 0 0 0 .73-2.73l-.22-.38a2 2 0 0 0-2.73-.73l-.15.08a2 2 0 0 1-2 0l-.43-.25a2 2 0 0 1-1-1.73V4a2 2 0 0 0-2-2z"/><circle cx="12" cy="12" r="3"/>',
    info: '<circle cx="12" cy="12" r="10"/><path d="M12 16v-4M12 8h.01"/>',
    upload: '<path d="M21 15v4a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2v-4"/><path d="m17 8-5-5-5 5M12 3v12"/>',
    download: '<path d="M21 15v4a2 2 0 0 1-2 2H5a2 2 0 0 1-2-2v-4"/><path d="m7 10 5 5 5-5M12 15V3"/>',
    wifi: '<path d="M5 12.55a11 11 0 0 1 14.08 0M1.42 9a16 16 0 0 1 21.16 0M8.53 16.11a6 6 0 0 1 6.95 0M12 20h.01"/>',
    temp: '<path d="M14 4v10.54a4 4 0 1 1-4 0V4a2 2 0 0 1 4 0Z"/>',
    drop: '<path d="M12 22a7 7 0 0 0 7-7c0-2-1-3.9-3-5.5s-3.5-4-4-6.5c-.5 2.5-2 4.9-4 6.5C6 11.1 5 13 5 15a7 7 0 0 0 7 7z"/>',
    fan: '<path d="M10.8 2.4c.8-.4 1.6-.4 2.4 0C15.8 3.7 15 8 12 12c-3-4-3.8-8.3-1.2-9.6zM21.6 10.8c.4.8.4 1.6 0 2.4C20.3 15.8 16 15 12 12c4-3 8.3-3.8 9.6-1.2zM13.2 21.6c-.8.4-1.6.4-2.4 0C8.2 20.3 9 16 12 12c3 4 3.8 8.3 1.2 9.6zM2.4 13.2c-.4-.8-.4-1.6 0-2.4C3.7 8.2 8 9 12 12c-4 3-8.3 3.8-9.6 1.2z"/>',
    wind: '<path d="M17.7 7.7a2.5 2.5 0 1 1 1.8 4.3H2M9.6 4.6A2 2 0 1 1 11 8H2M12.6 19.4A2 2 0 1 0 14 16H2"/>',
    sun: '<circle cx="12" cy="12" r="4"/><path d="M12 2v2M12 20v2M4.9 4.9l1.4 1.4M17.7 17.7l1.4 1.4M2 12h2M20 12h2M6.3 17.7l-1.4 1.4M19.1 4.9l-1.4 1.4"/>',
    moon: '<path d="M12 3a6 6 0 0 0 9 9 9 9 0 1 1-9-9Z"/>',
    leaf: '<path d="M11 20A7 7 0 0 1 9.8 6.1C15.5 5 17 4.5 19 2c1 2 2 4.2 2 8 0 5.5-4.8 10-10 10Z"/><path d="M2 21c0-3 1.9-5.4 5.1-6C9.5 14.5 12 13 13 12"/>',
    sprout: '<path d="M7 20h10M10 20c5.5-2.5.8-6.4 3-10"/><path d="M9.5 9.4c1.1.8 1.8 2.2 2.3 3.7-2 .4-3.5.4-4.8-.3-1.2-.6-2.3-1.9-3-4.2 2.8-.5 4.4 0 5.5.8zM14.1 6a7 7 0 0 0-1.1 4c1.9-.1 3.3-.6 4.3-1.4 1-1 1.6-2.3 1.7-4.6-2.7.1-4 1-4.9 2z"/>',
    flower: '<circle cx="12" cy="12" r="3"/><path d="M12 2a3 3 0 0 1 0 7 3 3 0 0 1 0-7zM12 15a3 3 0 0 1 0 7 3 3 0 0 1 0-7zM2 12a3 3 0 0 1 7 0 3 3 0 0 1-7 0zM15 12a3 3 0 0 1 7 0 3 3 0 0 1-7 0z"/>',
    gauge: '<path d="m12 14 4-4"/><path d="M3.3 19a10 10 0 1 1 17.4 0"/>',
    updown: '<path d="M12 2v20M8 6l4-4 4 4M8 18l4 4 4-4"/>',
    door: '<path d="M13 4h3a2 2 0 0 1 2 2v14M2 20h3M13 20h9M10 12v.01"/><path d="M13 4.6v16.1a.6.6 0 0 1-.8.6l-6-1.5a1 1 0 0 1-.7-1V5.8a2 2 0 0 1 1.5-1.9l4.5-1.1A1.2 1.2 0 0 1 13 4.6z"/>',
    alert: '<path d="m21.7 18-8-14a2 2 0 0 0-3.5 0l-8 14A2 2 0 0 0 4 21h16a2 2 0 0 0 1.7-3"/><path d="M12 9v4M12 17h.01"/>',
    check: '<circle cx="12" cy="12" r="10"/><path d="m9 12 2 2 4-4"/>',
    xc: '<circle cx="12" cy="12" r="10"/><path d="m15 9-6 6M9 9l6 6"/>',
    x: '<path d="M18 6 6 18M6 6l12 12"/>',
    bulb: '<path d="M15 14c.2-1 .7-1.7 1.5-2.5 1-.9 1.5-2.2 1.5-3.5A6 6 0 0 0 6 8c0 1 .2 2.2 1.5 3.5.7.7 1.3 1.5 1.5 2.5M9 18h6M10 22h4"/>',
    clock: '<circle cx="12" cy="12" r="10"/><path d="M12 6v6l4 2"/>',
    cal: '<rect x="3" y="4" width="18" height="18" rx="2"/><path d="M16 2v4M8 2v4M3 10h18"/>',
    play: '<path d="m7 4 13 8-13 8z"/>',
    stop: '<rect x="5" y="5" width="14" height="14" rx="2"/>',
    pause: '<rect x="6" y="4" width="4" height="16" rx="1"/><rect x="14" y="4" width="4" height="16" rx="1"/>',
    refresh: '<path d="M3 12a9 9 0 0 1 15-6.7L21 8M21 3v5h-5M21 12a9 9 0 0 1-15 6.7L3 16M3 21v-5h5"/>',
    trash: '<path d="M3 6h18M19 6v14a2 2 0 0 1-2 2H7a2 2 0 0 1-2-2V6M8 6V4a2 2 0 0 1 2-2h4a2 2 0 0 1 2 2v2"/>',
    eye: '<path d="M2 12s3-7 10-7 10 7 10 7-3 7-10 7-10-7-10-7Z"/><circle cx="12" cy="12" r="3"/>',
    eyeoff: '<path d="M9.9 9.9a3 3 0 1 0 4.2 4.2M10.7 5.1A10.4 10.4 0 0 1 12 5c7 0 10 7 10 7a13 13 0 0 1-1.7 2.7M6.6 6.6A13.5 13.5 0 0 0 2 12s3 7 10 7a9.7 9.7 0 0 0 5.4-1.6M2 2l20 20"/>',
    chip: '<rect x="5" y="5" width="14" height="14" rx="2"/><rect x="9" y="9" width="6" height="6"/><path d="M9 2v3M15 2v3M9 19v3M15 19v3M2 9h3M2 15h3M19 9h3M19 15h3"/>',
    box: '<path d="M21 8a2 2 0 0 0-1-1.7l-7-4a2 2 0 0 0-2 0l-7 4A2 2 0 0 0 3 8v8a2 2 0 0 0 1 1.7l7 4a2 2 0 0 0 2 0l7-4a2 2 0 0 0 1-1.7Z"/><path d="m3.3 7 8.7 5 8.7-5M12 22V12"/>',
    cloud: '<path d="M17.5 19H9a7 7 0 1 1 6.7-9h1.8a4.5 4.5 0 1 1 0 9Z"/>',
    bell: '<path d="M6 8a6 6 0 0 1 12 0c0 7 3 9 3 9H3s3-2 3-9M10.3 21a1.9 1.9 0 0 0 3.4 0"/>',
    chat: '<path d="M7.9 20A9 9 0 1 0 4 16.1L2 22Z"/>',
    link: '<path d="M10 13a5 5 0 0 0 7.5.5l3-3a5 5 0 0 0-7-7l-1.7 1.7M14 11a5 5 0 0 0-7.5-.5l-3 3a5 5 0 0 0 7 7l1.7-1.7"/>',
    edit: '<path d="M12 20h9M16.5 3.5a2.1 2.1 0 0 1 3 3L7 19l-4 1 1-4Z"/>',
    tag: '<path d="M12.6 2.6A2 2 0 0 0 11.2 2H4a2 2 0 0 0-2 2v7.2a2 2 0 0 0 .6 1.4l8.7 8.7a2.4 2.4 0 0 0 3.4 0l6.6-6.6a2.4 2.4 0 0 0 0-3.4z"/><circle cx="7.5" cy="7.5" r="1.5"/>',
    target: '<circle cx="12" cy="12" r="10"/><circle cx="12" cy="12" r="6"/><circle cx="12" cy="12" r="2"/>',
    shield: '<path d="M20 13c0 5-3.5 7.5-7.7 9a1 1 0 0 1-.7 0C7.5 20.5 4 18 4 13V6a1 1 0 0 1 1-1c2 0 4.5-1.2 6.2-2.7a1.2 1.2 0 0 1 1.6 0C14.5 3.8 17 5 19 5a1 1 0 0 1 1 1z"/>',
    heart: '<path d="M19 14c1.5-1.5 3-3.2 3-5.5A5.5 5.5 0 0 0 16.5 3c-1.8 0-3 .5-4.5 2-1.5-1.5-2.7-2-4.5-2A5.5 5.5 0 0 0 2 8.5c0 2.3 1.5 4 3 5.5l7 7Z"/>',
    pulse: '<path d="M22 12h-4l-3 9L9 3l-3 9H2"/>',
    file: '<path d="M15 2H6a2 2 0 0 0-2 2v16a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2V7Z"/><path d="M14 2v4a2 2 0 0 0 2 2h4M16 13H8M16 17H8"/>',
    chart: '<path d="M3 3v18h18"/><path d="m19 9-5 5-4-4-3 3"/>',
    spark: '<path d="m12 3-1.9 5.8a2 2 0 0 1-1.3 1.3L3 12l5.8 1.9a2 2 0 0 1 1.3 1.3L12 21l1.9-5.8a2 2 0 0 1 1.3-1.3L21 12l-5.8-1.9a2 2 0 0 1-1.3-1.3Z"/>',
    power: '<path d="M12 2v10M18.4 6.6a9 9 0 1 1-12.8 0"/>',
    lock: '<rect x="3" y="11" width="18" height="11" rx="2"/><path d="M7 11V7a5 5 0 0 1 10 0v4"/>',
    plus: '<path d="M12 5v14M5 12h14"/>',
    minus: '<path d="M5 12h14"/>',
    up: '<path d="m5 12 7-7 7 7M12 19V5"/>',
    down: '<path d="m19 12-7 7-7-7M12 5v14"/>',
    hourglass: '<path d="M5 22h14M5 2h14M17 22v-4.2a2 2 0 0 0-.6-1.4L12 12l-4.4 4.4a2 2 0 0 0-.6 1.4V22M7 2v4.2a2 2 0 0 0 .6 1.4L12 12l4.4-4.4a2 2 0 0 0 .6-1.4V2"/>',
    zap: '<path d="M13 2 3 14h9l-1 8 10-12h-9l1-8z"/>',
    moonsun: '<path d="M12 3a9 9 0 1 0 9 9 7 7 0 0 1-9-9Z"/>',
    sliders: '<path d="M4 21v-7M4 10V3M12 21v-9M12 8V3M20 21v-5M20 12V3M1 14h6M9 8h6M17 16h6"/>',
    home2: '<path d="M3 21h18M5 21V7l7-4 7 4v14M9 21v-6h6v6"/>',
  };
  L.icon = (n, cls) => '<svg class="ic' + (cls ? ' ' + cls : '') + '" aria-hidden="true"><use href="#i-' + n + '"/></svg>';
  function injectSprite() {
    let s = '<svg xmlns="http://www.w3.org/2000/svg" style="display:none">';
    for (const k in IC) s += '<symbol id="i-' + k + '" viewBox="0 0 24 24">' + IC[k] + '</symbol>';
    D.body.insertAdjacentHTML('afterbegin', s + '</svg>');
  }

  /* ── Formatierung ───────────────────────────────────────────────── */
  const ok = (v) => v !== null && v !== undefined && v !== '' && !(typeof v === 'number' && isNaN(v));
  L.has = ok;
  L.esc = (s) => String(s == null ? '' : s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
  /** Zahl mit deutschem Komma; '–' wenn kein Wert */
  L.n = (v, d = 1, unit = '') => {
    if (!ok(v)) return '–';
    const x = Number(v);
    if (!isFinite(x)) return '–';
    return x.toFixed(d).replace('.', ',') + (unit ? ' ' + unit : '');
  };
  L.dur = (sec) => {
    sec = Math.max(0, Math.floor(Number(sec) || 0));
    const d = Math.floor(sec / 86400), h = Math.floor((sec % 86400) / 3600), m = Math.floor((sec % 3600) / 60), s = sec % 60;
    if (d) return d + ' T ' + h + ' h ' + m + ' min';
    if (h) return h + ' h ' + m + ' min';
    if (m) return m + ' min ' + (s ? s + ' s' : '');
    return s + ' s';
  };
  const p2 = (x) => String(x).padStart(2, '0');
  L.p2 = p2;
  L.date = (ep) => { if (!ep) return '–'; const t = new Date(ep * 1000); return p2(t.getDate()) + '.' + p2(t.getMonth() + 1) + '.' + t.getFullYear(); };
  L.dt = (ep) => { if (!ep) return '–'; const t = new Date(ep * 1000); return L.date(ep) + ', ' + p2(t.getHours()) + ':' + p2(t.getMinutes()); };
  L.kb = (b) => (b >= 1048576 ? L.n(b / 1048576, 1, 'MB') : L.n(b / 1024, 0, 'KB'));
  /** Gerätezeit vereinheitlichen: "DD.MM.YY HH:MM:SS" (NTP) oder "DD-MM-YYYY HH-MM-SS" (RTC) → "DD.MM.YYYY HH:MM" */
  L.ntp = (t) => {
    if (!t) return '';
    let m = /^(\d\d)-(\d\d)-(\d{4}) (\d\d)-(\d\d)/.exec(t);
    if (m) return m[1] + '.' + m[2] + '.' + m[3] + ' ' + m[4] + ':' + m[5];
    m = /^(\d\d)\.(\d\d)\.(\d\d) (\d\d):(\d\d)/.exec(t);
    if (m) return m[1] + '.' + m[2] + '.20' + m[3] + ' ' + m[4] + ':' + m[5];
    return t;
  };
  /** Phasennamen aus grow_ablauf.json (englisch) eindeutschen */
  L.phase = (p) => {
    if (!p) return '';
    if (/\(profi\)/i.test(p)) return p;
    if (/seed|keim/i.test(p)) return 'Keimling';
    if (/veg|wachs/i.test(p)) return 'Wachstum';
    if (/flower|blüte|bluete/i.test(p)) return 'Blüte';
    return p;
  };
  /** WLAN-Signal als Stufe 0–4 */
  L.rssiLvl = (r) => (!ok(r) || r <= -127 || r === 0 ? 0 : r >= -55 ? 4 : r >= -65 ? 3 : r >= -75 ? 2 : 1);
  L.bars = (r) => { const l = L.rssiLvl(r); let h = '<span class="bars" aria-hidden="true">'; for (let i = 1; i <= 4; i++) h += '<i class="' + (i <= l ? 'on' : '') + '" style="height:' + (i * 25) + '%"></i>'; return h + '</span>'; };
  /** CSS-Variable lesen (für Canvas-Farben passend zum Theme) */
  L.css = (v) => getComputedStyle(D.documentElement).getPropertyValue(v).trim();
  /** Topfliste (pots.json), einmal geladen */
  let potsP = null;
  L.pots = () => potsP || (potsP = L.get('/pots.json').then((a) => (Array.isArray(a) ? a : [])).catch(() => [{ name: 'Benutzerdefiniert', height_mm: -1 }]));
  /** Canvas auf Gerätepixel skalieren; gibt 2D-Kontext mit CSS-Pixel-Koordinaten zurück */
  L.canvas = (cv, h) => {
    const w = cv.clientWidth || 300, dpr = Math.min(2, W.devicePixelRatio || 1);
    if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
    cv.style.height = h + 'px';
    const c = cv.getContext('2d');
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    c.clearRect(0, 0, w, h);
    return { c, w, h };
  };

  /** Text nur bei Änderung schreiben (vermeidet unnötige Re-Layouts) */
  L.set = (id, txt, cls) => {
    const el = typeof id === 'string' ? byId(id) : id;
    if (!el) return el;
    txt = txt == null ? '' : String(txt);
    if (el.textContent !== txt) el.textContent = txt;
    if (cls !== undefined) { const base = el.dataset.cls != null ? el.dataset.cls : (el.dataset.cls = el.className); const c = base + (cls ? ' ' + cls : ''); if (el.className !== c) el.className = c; }
    return el;
  };
  L.html = (id, h) => { const el = typeof id === 'string' ? byId(id) : id; if (el && el.innerHTML !== h) el.innerHTML = h; return el; };
  L.show = (id, on) => { const el = typeof id === 'string' ? byId(id) : id; if (el) el.classList.toggle('hide', !on); return el; };

  /* ── API ────────────────────────────────────────────────────────── */
  const ERR = {
    'bad json': 'Ungültige Anfrage.',
    'Drying mode active': 'Die Trocknung läuft – bitte zuerst beenden.',
    'Grow mode active': 'Ein Grow läuft – bitte zuerst beenden.',
    'grow not started': 'Es läuft kein Grow.',
    'update running': 'Es läuft bereits ein Update.',
    'wifi not connected': 'Kein WLAN verbunden – dafür braucht die Box Internet.',
    'phone or key missing': 'Bitte Telefonnummer und API-Key eintragen.',
    busy: 'Es läuft bereits ein Versand – bitte kurz warten.',
    'no memory': 'Das Gerät ist gerade ausgelastet – bitte gleich noch einmal versuchen.',
    'notifications disabled': 'Benachrichtigungen sind deaktiviert.',
    'send failed': 'Senden fehlgeschlagen – Telefonnummer und API-Key prüfen.',
    'no tof': 'Abstandssensor nicht verfügbar.',
    'calibration running': 'Kalibrierung läuft bereits.',
    'correction out of range': 'Korrektur außerhalb des erlaubten Bereichs.',
    'height out of range': 'Die Pflanzenhöhe muss zwischen 10 und 800 mm liegen.',
    'led adjust out of range': 'Das weicht mehr als 30 mm von den Maßen der Box ab. Bitte nachmessen und Topf- und Gehäusehöhe prüfen.',
    'scan busy': 'Die LED ist gerade beschäftigt – bitte gleich noch einmal versuchen.',
    'door open': 'Die Tür ist offen. Bitte schließen und neu starten.',
    'motor error': 'Der Motor antwortet nicht.',
    'plant too tall': 'Die Pflanze reicht zu nah an die LED, für eine Messfahrt fehlt der Platz.',
    'plant too small': 'Die Pflanze ist noch zu klein: Die LED kommt nicht nah genug heran.',
    'height mismatch': 'Die Pflanze ist deutlich näher als nach der eingegebenen Höhe möglich. Bitte Pflanzenhöhe, Topfhöhe und Erdstand prüfen.',
    'scan timeout': 'Die Fahrt hat zu lange gedauert.',
    'scan stopped': 'Auf deinen Wunsch beendet.',
    'scan interrupted': 'Grow oder Trocknung wurde in der Zwischenzeit umgeschaltet.',
    'no ctrl': 'Regelung nicht verfügbar.',
    'unknown action': 'Unbekannte Aktion.',
    'invalid name': 'Ungültiger Name – nur Buchstaben, Ziffern und Bindestrich (max. 15 Zeichen).',
    'cabinet must be 80 or 100': 'Gehäusehöhe muss 80 oder 100 cm sein.',
    'missing phases array': 'Phasendaten fehlen.',
    'temp not found': 'Upload unvollständig – bitte erneut versuchen.',
  };
  L.err = (e) => ERR[e] || String(e || '');
  function errText(j, st) {
    const e = j && (j.error || j.err);
    if (e) return ERR[e] || String(e);
    if (st === 404) return 'Funktion auf dem Gerät nicht gefunden (Firmware aktuell?).';
    if (st >= 500) return 'Gerät meldet einen Fehler (' + st + ').';
    return 'Anfrage fehlgeschlagen (' + st + ').';
  }
  /** fetch-Wrapper: JSON rein/raus, Timeout, deutsche Fehlermeldungen.
      opt: {method, body, timeout, accept:[status...], text:true} */
  L.api = async function (url, opt) {
    opt = opt || {};
    const o = { method: opt.method || (opt.body !== undefined ? 'POST' : 'GET'), headers: {}, cache: 'no-store' };
    if (opt.body !== undefined) { o.headers['Content-Type'] = 'application/json'; o.body = typeof opt.body === 'string' ? opt.body : JSON.stringify(opt.body); }
    const ctl = W.AbortController ? new AbortController() : null;
    if (ctl) o.signal = ctl.signal;
    const tm = setTimeout(() => ctl && ctl.abort(), opt.timeout || 12000);
    let r;
    try { r = await fetch(BASE + url, o); }
    catch (e) { const er = new Error(e && e.name === 'AbortError' ? 'Zeitüberschreitung – das Gerät antwortet nicht.' : 'Keine Verbindung zum Gerät.'); er.net = true; throw er; }
    finally { clearTimeout(tm); }
    const txt = await r.text();
    if (opt.text) { if (!r.ok) throw new Error(errText(null, r.status)); return txt; }
    let j;
    try { j = txt ? JSON.parse(txt) : {}; } catch (e) { j = { raw: txt }; }
    if (!r.ok && !(opt.accept || []).includes(r.status)) { const er = new Error(errText(j, r.status)); er.status = r.status; er.data = j; throw er; }
    if (j && typeof j === 'object') Object.defineProperty(j, '_status', { value: r.status });
    return j;
  };
  L.get = (u, o) => L.api(u, o);
  L.post = (u, b, o) => L.api(u, Object.assign({ body: b === undefined ? {} : b }, o));
  L.del = (u) => L.api(u, { method: 'DELETE' });

  /** Button während einer Aktion sperren (verhindert Doppelklicks),
      Fehler als Toast melden. Gibt das Ergebnis oder undefined zurück. */
  L.run = async function (btn, fn, okMsg) {
    if (btn && (btn.classList.contains('busy') || btn.disabled)) return;
    if (btn) { btn.classList.add('busy'); btn.setAttribute('aria-busy', 'true'); }
    try {
      const r = await fn();
      if (okMsg) L.toast(okMsg, 'ok');
      return r === undefined ? true : r;
    } catch (e) {
      L.toast(e && e.message ? e.message : String(e), 'err', 5000);
    } finally {
      if (btn) { btn.classList.remove('busy'); btn.removeAttribute('aria-busy'); }
    }
  };

  /* ── Toasts ─────────────────────────────────────────────────────── */
  L.toast = function (msg, type = 'ok', ms) {
    let box = byId('lgxToasts');
    if (!box) { box = D.createElement('div'); box.id = 'lgxToasts'; box.className = 'toasts'; box.setAttribute('role', 'status'); box.setAttribute('aria-live', 'polite'); D.body.appendChild(box); }
    const ic = { ok: 'check', err: 'xc', warn: 'alert', info: 'info' }[type] || 'info';
    const t = D.createElement('div');
    t.className = 'toast ' + type;
    t.innerHTML = L.icon(ic) + '<div>' + L.esc(msg) + '</div>';
    box.appendChild(t);
    while (box.children.length > 3) box.firstChild.remove();
    const close = () => { t.classList.add('out'); setTimeout(() => t.remove(), 260); };
    t.onclick = close;
    setTimeout(close, ms || (type === 'err' ? 5000 : 3000));
  };

  /* ── Dialoge ────────────────────────────────────────────────────── */
  /** Modaler Dialog. buttons: [{label, cls, value}] – Promise mit value
      (Escape/Abbrechen = null). body: HTML-String oder Element. */
  L.modal = function (o) {
    return new Promise((res) => {
      const d = D.createElement('dialog');
      const btns = (o.buttons || [{ label: 'Schließen', value: null }]).map((b, i) =>
        '<button type="button" class="btn ' + (b.cls || '') + '" data-i="' + i + '">' + L.esc(b.label) + '</button>').join('');
      d.innerHTML = '<div class="dlg" role="document"><div class="dlg-h">' + (o.icon ? '<span class="ic-box ' + (o.tone || '') + '" style="width:34px;height:34px;border-radius:9px;display:grid;place-items:center;background:var(--' + (o.tone || 'acc') + '-soft);color:var(--' + (o.tone || 'acc') + ')">' + L.icon(o.icon) + '</span>' : '') +
        '<h3>' + L.esc(o.title || '') + '</h3><button type="button" class="btn btn-g btn-icon" data-x aria-label="Schließen">' + L.icon('x') + '</button></div>' +
        '<div class="dlg-b"></div><div class="dlg-f">' + btns + '</div></div>';
      const b = $('.dlg-b', d);
      if (typeof o.body === 'string') b.innerHTML = o.body; else if (o.body) b.appendChild(o.body);
      L.enhance(b);
      D.body.appendChild(d);
      let val = null;
      d.addEventListener('click', (e) => {
        const t = e.target.closest('button');
        if (e.target === d) { d.close(); return; } // Klick auf Hintergrund
        if (!t) return;
        if (t.hasAttribute('data-x')) { d.close(); return; }
        if (t.dataset.i != null) {
          if (t.classList.contains('busy')) return;
          const bt = o.buttons[+t.dataset.i];
          if (bt.check) {
            const r = bt.check(d);
            // asynchrone Prüfung (z.B. Speichern): Dialog bleibt offen bis Erfolg
            if (r && r.then) { t.classList.add('busy'); r.then((okk) => { t.classList.remove('busy'); if (okk) { val = bt.value; d.close(); } }, () => t.classList.remove('busy')); return; }
            if (!r) return;
          }
          val = bt.value; d.close();
        }
      });
      d.addEventListener('close', () => { res(val); setTimeout(() => d.remove(), 50); });
      d.showModal();
      if (o.onOpen) o.onOpen(d);
      const f = $('[autofocus]', d) || $('.dlg-f .btn-p, .dlg-f .btn-d', d);
      if (f) f.focus();
    });
  };
  /** Sicherheitsabfrage → Promise<boolean> */
  L.confirm = (o) => L.modal({
    title: o.title, body: o.text, icon: o.icon || (o.danger ? 'alert' : 'info'), tone: o.danger ? 'err' : (o.tone || 'info'),
    buttons: [{ label: o.cancel || 'Abbrechen', value: false }, { label: o.ok || 'OK', cls: o.danger ? 'btn-d' : 'btn-p', value: true }],
  }).then((v) => v === true);

  const LEGAL = '<div class="md" style="font-size:13.5px">' +
    '<h3>1. Software-Lizenz (LuminaGrowX)</h3><p>Diese Software ist geistiges Eigentum von <strong>Martin Teske</strong>. Dem Nutzer wird ein nicht-exklusives Recht eingeräumt, die Software ausschließlich für den Betrieb der <strong>LisaPro Growbox</strong> im privaten Rahmen zu nutzen.</p>' +
    '<p>LuminaGrowX ist kostenlose Software (Freeware). Der Quellcode ist öffentlich einsehbar, steht aber unter keiner Open-Source-Lizenz: Eine kommerzielle Verwertung, Dekompilierung oder die Verbreitung veränderter Versionen ist ohne vorherige Zustimmung nicht gestattet.</p>' +
    '<h3>2. Hinweis zum Produkt</h3><p>Bei der Growbox "LisaPro" handelt es sich um einen technischen Bausatz. Die LisaPro Growbox ist ein Produkt von <strong>MutualGarden.de</strong>. Da der Zusammenbau, die Verkabelung und die Inbetriebnahme durch den Kunden (Endnutzer) erfolgt, liegt die Verantwortung für die elektrische Sicherheit und die bauliche Integrität vollständig beim ausführenden Nutzer.</p>' +
    '<h3>3. Haftungsausschluss</h3><div class="tip" style="display:block;color:var(--text)"><strong>WICHTIG:</strong> Die Nutzung dieser Software erfolgt auf eigene Gefahr ("as is"). Der Software-Entwickler (Martin Teske) sowie der Kooperationspartner (MutualGarden) übernehmen keinerlei Haftung für:<ul><li>Schäden durch unsachgemäßen Zusammenbau des Bausatzes.</li><li>Sach- oder Folgeschäden (z. B. Brände, Wasserschäden, elektrische Defekte), die durch Fehlfunktionen der Hardware resultieren könnten.</li><li>Ernteausfälle oder das Absterben von Pflanzen.</li></ul></div>' +
    '<h3>4. Urheberrecht &amp; Marken</h3><p>Das Urheberrecht an der Steuerungs-Software liegt bei Martin Teske. Sämtliche Rechte am Gehäuse-Design sowie der Marke "LisaPro" liegen exklusiv bei <a href="https://mutualgarden.de" target="_blank" rel="noopener">MutualGarden.de</a>.</p>' +
    '<h3>Kontakt</h3><p>Fragen, Fehlerberichte und Wünsche zur Software bitte als Issue auf GitHub:<br><a href="https://github.com/SleXx88/LuminaGrowX/issues" target="_blank" rel="noopener">github.com/SleXx88/LuminaGrowX/issues</a></p></div>';
  L.legal = () => L.modal({ title: 'Lizenzen & Rechtliches', icon: 'shield', body: LEGAL });

  /** Kurz-Hilfen: <button class="qh" data-help="key">?</button>, Texte je Seite in LGX.HELP = {key:[Titel, HTML]} */
  L.HELP = {};
  D.addEventListener('click', (e) => {
    const b = e.target.closest && e.target.closest('[data-help]');
    if (!b) return;
    e.preventDefault();
    const h = L.HELP[b.dataset.help];
    if (h) L.modal({ title: h[0], icon: 'info', tone: 'info', body: '<div class="md">' + h[1] + '</div>' });
  });

  /** Neustart abwarten: blockierender Hinweis, Seite lädt neu sobald das
      Gerät wieder antwortet. o: {msg, host, to, delay} */
  L.waitReboot = function (o) {
    o = o || {};
    L.liveStop();
    setConn('wait', 'Neustart…');
    const d = D.createElement('dialog');
    d.innerHTML = '<div class="dlg"><div class="dlg-b center" style="padding:26px 20px"><div class="spin" style="width:38px;height:38px;border-width:3px;margin:4px auto 16px"></div>' +
      '<h3 style="color:var(--text);margin-bottom:6px">' + L.esc(o.msg || 'Das Gerät startet neu…') + '</h3><p id="rbSub">Die Seite lädt automatisch neu, sobald die Box wieder erreichbar ist (meist 10–30 s).</p></div></div>';
    d.addEventListener('cancel', (e) => e.preventDefault());
    D.body.appendChild(d);
    d.showModal();
    const t0 = Date.now();
    let down = false, hinted = false;
    const go = () => { location.href = o.to || location.pathname + location.hash; };
    const ping = async () => {
      try {
        const j = await L.get('/api/status', { timeout: 3500 });
        if (down || (j.uptime_s != null && j.uptime_s < 120) || Date.now() - t0 > 60000) return go();
      } catch (e) { down = true; }
      if (!hinted && Date.now() - t0 > 75000) {
        hinted = true;
        L.html($('#rbSub', d), o.hint || ('Die Box meldet sich noch nicht. Falls sie eine neue Adresse hat, versuche ' + (o.host ? '<a href="http://' + L.esc(o.host) + '.local/">' + L.esc(o.host) + '.local</a> oder ' : '') + 'die IP-Adresse aus deinem Router.'));
      }
      setTimeout(ping, 2500);
    };
    setTimeout(ping, o.delay || 4000);
  };

  /* ── Formulare: Validierung ─────────────────────────────────────── */
  const fieldOf = (el) => el.closest('.field') || el.parentElement;
  function msgFor(el) {
    const v = el.validity, u = el.dataset.unit ? ' ' + el.dataset.unit : '';
    const fmt = (x) => String(x).replace('.', ',');
    if (el._check) { const m = el._check(el); if (m) return m; }
    if (v.valueMissing) return el.dataset.req || 'Bitte ausfüllen.';
    if (v.badInput) return 'Bitte eine gültige Zahl eingeben.';
    if (v.rangeUnderflow) return 'Mindestens ' + fmt(el.min) + u + '.';
    if (v.rangeOverflow) return 'Höchstens ' + fmt(el.max) + u + '.';
    if (v.stepMismatch) return 'Nur Schritte von ' + fmt(el.step) + u + ' möglich.';
    if (v.tooLong) return 'Höchstens ' + el.maxLength + ' Zeichen.';
    if (v.tooShort) return 'Mindestens ' + el.minLength + ' Zeichen.';
    if (v.patternMismatch || v.typeMismatch) return el.dataset.msg || 'Ungültiges Format.';
    return '';
  }
  /** Ein Feld prüfen; zeigt Meldung im .emsg des Feldes */
  L.checkField = function (el) {
    if (el.disabled || el.closest('.hide')) { setInvalid(el, ''); return true; }
    let m = '';
    if (el._check) { el.setCustomValidity(''); m = el._check(el) || ''; el.setCustomValidity(m); }
    if (!m && !el.checkValidity()) m = msgFor(el);
    setInvalid(el, m);
    return !m;
  };
  function setInvalid(el, m) {
    const f = fieldOf(el);
    if (!f) return;
    let e = $('.emsg', f);
    if (!e && m) { e = D.createElement('div'); e.className = 'emsg'; f.appendChild(e); }
    if (e) e.textContent = m;
    f.classList.toggle('invalid', !!m);
    el.setAttribute('aria-invalid', m ? 'true' : 'false');
  }
  /** Alle Eingaben eines Bereichs prüfen; fokussiert das erste fehlerhafte Feld */
  L.validate = function (root) {
    let first = null;
    $$('input,select,textarea', root).forEach((el) => { if (el.type !== 'button' && !L.checkField(el) && !first) first = el; });
    if (first) {
      first.scrollIntoView({ block: 'center', behavior: 'smooth' });
      setTimeout(() => first.focus({ preventScroll: true }), 250);
      L.toast('Bitte die markierten Eingaben prüfen.', 'warn');
    }
    return !first;
  };
  // Live-Rückmeldung: Fehler verschwinden beim Tippen, erscheinen beim Verlassen
  D.addEventListener('input', (e) => { const el = e.target; const f = el.closest && el.closest('.field.invalid'); if (f) L.checkField(el); });
  D.addEventListener('focusout', (e) => { const el = e.target; if (el.matches && el.matches('input:not([type=checkbox]):not([type=radio]),select,textarea') && el.value !== '') L.checkField(el); });

  /** Zahleneingaben mit −/+ und Einheit aufwerten:
      <div class="ig num"><input type="number" min max step data-unit="%"></div> */
  L.enhance = function (root) {
    $$('.ig.num', root).forEach((g) => {
      if (g.dataset.ok) return;
      g.dataset.ok = 1;
      const inp = $('input', g);
      inp.setAttribute('inputmode', (inp.step && inp.step.indexOf('.') >= 0) || inp.min < 0 ? 'decimal' : 'numeric');
      const mk = (dir, lbl) => { const b = D.createElement('button'); b.type = 'button'; b.className = 'stp'; b.tabIndex = -1; b.setAttribute('aria-label', lbl); b.textContent = dir > 0 ? '+' : '−'; b.onclick = () => L.stepNum(inp, dir); return b; };
      g.insertBefore(mk(-1, 'Verringern'), inp);
      if (inp.dataset.unit) { const u = D.createElement('span'); u.className = 'u'; u.textContent = inp.dataset.unit; g.appendChild(u); }
      g.appendChild(mk(1, 'Erhöhen'));
      // Beim Verlassen in den gültigen Bereich holen statt Fehler stehen zu lassen
      inp.addEventListener('change', () => L.clampNum(inp, true));
    });
    $$('input[type=range]', root).forEach((r) => { const upd = () => r.style.setProperty('--p', ((r.value - r.min) / ((r.max - r.min) || 1)) * 100 + '%'); r.addEventListener('input', upd); upd(); r._upd = upd; });
    $$('.pw', root).forEach((p) => {
      if (p.dataset.ok) return; p.dataset.ok = 1;
      const i = $('input', p), b = D.createElement('button');
      b.type = 'button'; b.setAttribute('aria-label', 'Passwort anzeigen'); b.innerHTML = L.icon('eye');
      b.onclick = () => { const s = i.type === 'password'; i.type = s ? 'text' : 'password'; b.innerHTML = L.icon(s ? 'eyeoff' : 'eye'); };
      p.appendChild(b);
    });
  };
  const dec = (s) => { s = String(s || ''); const i = s.indexOf('.'); return i < 0 ? 0 : s.length - i - 1; };
  L.stepNum = function (inp, dir) {
    if (inp.disabled || inp.readOnly) return;
    // data-step: Schrittweite der ±-Tasten (gröber als die erlaubte Eingabe-Genauigkeit "step")
    const st = parseFloat(inp.dataset.step || inp.step) || 1, mn = inp.min !== '' ? +inp.min : -Infinity, mx = inp.max !== '' ? +inp.max : Infinity;
    let v = parseFloat(inp.value);
    if (isNaN(v)) v = isFinite(mn) ? mn : 0;
    v = Math.min(mx, Math.max(mn, v + dir * st));
    inp.value = +v.toFixed(Math.max(dec(inp.step), dec(inp.dataset.step)));
    inp.dispatchEvent(new Event('input', { bubbles: true }));
    inp.dispatchEvent(new Event('change', { bubbles: true }));
  };
  /** Wert auf min/max und Schrittweite runden; meldet Korrekturen dezent */
  L.clampNum = function (inp, notify) {
    if (inp.value === '') return;
    const v0 = parseFloat(inp.value);
    if (isNaN(v0)) return;
    const st = parseFloat(inp.step) || 0, mn = inp.min !== '' ? +inp.min : -Infinity, mx = inp.max !== '' ? +inp.max : Infinity;
    let v = Math.min(mx, Math.max(mn, v0));
    if (st) { const base = isFinite(mn) ? mn : 0; v = base + Math.round((v - base) / st) * st; v = Math.min(mx, Math.max(mn, v)); }
    const s = st ? v.toFixed(dec(inp.step)) : String(v);
    if (parseFloat(s) !== v0) {
      inp.value = s;
      inp.dispatchEvent(new Event('input', { bubbles: true }));
      if (notify) {
        const lab = inp.dataset.label || (fieldOf(inp) && $('label', fieldOf(inp)) ? $('label', fieldOf(inp)).textContent.trim() : 'Wert');
        L.toast(lab + ': auf ' + s.replace('.', ',') + (inp.dataset.unit ? ' ' + inp.dataset.unit : '') + ' angepasst (erlaubt ' + String(inp.min).replace('.', ',') + '–' + String(inp.max).replace('.', ',') + ').', 'info');
      }
    }
    L.checkField(inp);
  };

  /* ── Werte lesen/schreiben ─────────────────────────────────────── */
  L.val = function (el) {
    el = typeof el === 'string' ? byId(el) : el;
    if (!el) return undefined;
    if (el.type === 'checkbox') return el.checked;
    if (el.type === 'number' || el.type === 'range') return el.value === '' ? null : parseFloat(el.value);
    if (el.classList.contains('seg') || el.dataset.radio != null) { const c = $('input:checked', el); return c ? c.value : null; }
    return el.value;
  };
  L.setVal = function (el, v) {
    el = typeof el === 'string' ? byId(el) : el;
    if (!el || v === undefined) return;
    if (el.type === 'checkbox') el.checked = !!v;
    else if (el.classList.contains('seg') || el.dataset.radio != null) { $$('input', el).forEach((i) => (i.checked = String(i.value) === String(v))); }
    else el.value = v == null ? '' : v;
    if (el._upd) el._upd();
  };

  /* ── Änderungs-Tracking je Bereich ──────────────────────────────── */
  const trackers = [];
  /** Merkt sich den Zustand eines Bereichs; Speichern-Button ist nur bei
      Änderungen aktiv, beim Verlassen der Seite wird gewarnt. */
  L.track = function (root, saveBtn, onDirty) {
    const t = {
      root, snapV: '', dirty: false,
      read() { return JSON.stringify($$('input,select,textarea', root).filter((e) => e.id || e.name).map((e) => (e.type === 'checkbox' || e.type === 'radio') ? e.checked : e.value)); },
      snap() { t.snapV = t.read(); t.upd(); },
      upd() { const d = t.read() !== t.snapV; if (d !== t.dirty) { t.dirty = d; root.classList.toggle('dirty', d); if (onDirty) onDirty(d); } if (saveBtn) saveBtn.disabled = !d; },
    };
    root.addEventListener('input', () => t.upd());
    root.addEventListener('change', () => t.upd());
    trackers.push(t);
    t.snap();
    return t;
  };
  /** Zusätzliche Prüfungen für Bereiche mit eigenem Datenmodell (z.B. Phasen) */
  L.dirtyFns = [];
  L.anyDirty = () => trackers.some((t) => t.dirty) || L.dirtyFns.some((f) => f());
  W.addEventListener('beforeunload', (e) => { if (L.anyDirty()) { e.preventDefault(); e.returnValue = ''; } });

  /* ── Mini-Liniendiagramm (SVG) ──────────────────────────────────── */
  /** series: [{data:[[x,y]...], color, label, dash}], opt: {xMin,xMax,yMin,yMax,xFmt,yFmt,band:[y1,y2]}.
      Rückgabe: Achsen-Umrechnung {X,Y,x0,x1,pl,pr,w} für ein Fadenkreuz, ohne Daten undefined. */
  L.chart = function (svg, series, opt) {
    opt = opt || {};
    const w = svg.clientWidth || 600, h = svg.clientHeight || 180, pl = 34, pr = 8, pt = 8, pb = 20;
    let xs = [], ys = [];
    series.forEach((s) => s.data.forEach((p) => { if (ok(p[1])) { xs.push(p[0]); ys.push(p[1]); } }));
    if (!xs.length) { svg.innerHTML = '<text x="50%" y="50%" text-anchor="middle" class="ax">Noch keine Daten</text>'; return; }
    let x0 = opt.xMin != null ? opt.xMin : Math.min.apply(0, xs), x1 = opt.xMax != null ? opt.xMax : Math.max.apply(0, xs);
    let y0 = opt.yMin != null ? opt.yMin : Math.min.apply(0, ys), y1 = opt.yMax != null ? opt.yMax : Math.max.apply(0, ys);
    if (opt.band) { y0 = Math.min(y0, opt.band[0]); y1 = Math.max(y1, opt.band[1]); }
    if (x1 === x0) x1 = x0 + 1;
    if (y1 === y0) { y1 += 1; y0 -= 1; }
    const padY = (y1 - y0) * 0.08; if (opt.yMin == null) y0 -= padY; if (opt.yMax == null) y1 += padY;
    const X = (x) => pl + ((x - x0) / (x1 - x0)) * (w - pl - pr), Y = (y) => pt + (1 - (y - y0) / (y1 - y0)) * (h - pt - pb);
    const yf = opt.yFmt || ((v) => L.n(v, 0)), xf = opt.xFmt || ((v) => String(Math.round(v)));
    let s = '';
    if (opt.band) s += '<rect x="' + pl + '" width="' + (w - pl - pr) + '" y="' + Y(opt.band[1]) + '" height="' + Math.max(0, Y(opt.band[0]) - Y(opt.band[1])) + '" style="fill:var(--ok-soft)"/>';
    for (let i = 0; i <= 3; i++) { const v = y0 + ((y1 - y0) * i) / 3, y = Y(v); s += '<line class="gl" x1="' + pl + '" x2="' + (w - pr) + '" y1="' + y + '" y2="' + y + '"/><text class="ax" x="' + (pl - 5) + '" y="' + (y + 3) + '" text-anchor="end">' + yf(v) + '</text>'; }
    for (let i = 0; i <= 4; i++) { const v = x0 + ((x1 - x0) * i) / 4; s += '<text class="ax" x="' + X(v) + '" y="' + (h - 5) + '" text-anchor="' + (i === 0 ? 'start' : i === 4 ? 'end' : 'middle') + '">' + L.esc(xf(v)) + '</text>'; }
    series.forEach((se) => {
      let d = '', pen = false;
      se.data.forEach((p) => { if (!ok(p[1])) { pen = false; return; } d += (pen ? 'L' : 'M') + X(p[0]).toFixed(1) + ' ' + Y(p[1]).toFixed(1); pen = true; });
      s += '<path class="ln" d="' + d + '" style="stroke:' + se.color + '"' + (se.dash ? ' stroke-dasharray="4 4"' : '') + '/>';
      if (se.data.length === 1 && ok(se.data[0][1])) s += '<circle cx="' + X(se.data[0][0]) + '" cy="' + Y(se.data[0][1]) + '" r="3" style="fill:' + se.color + '"/>';
    });
    svg.setAttribute('viewBox', '0 0 ' + w + ' ' + h);
    svg.innerHTML = s;
    return { X, Y, x0, x1, pl, pr, w };
  };

  /* ── Theme ──────────────────────────────────────────────────────── */
  L.setTheme = (t) => { try { if (t) localStorage.lgxTheme = t; else localStorage.removeItem('lgxTheme'); } catch (e) { /* privat */ } D.documentElement.dataset.theme = t || (W.matchMedia && matchMedia('(prefers-color-scheme: light)').matches ? 'light' : 'dark'); };

  /* ── App-Rahmen ─────────────────────────────────────────────────── */
  const NAV = [['dash', '/', 'home', 'Übersicht'], ['grow', '/grow', 'leaf', 'Grow'], ['settings', '/settings', 'sliders', 'Einstellungen'], ['info', '/info', 'pulse', 'System'], ['update', '/update', 'upload', 'Update']];
  function shell() {
    const page = D.body.dataset.page || '';
    const minimal = page === 'setup';
    const nav = (cls) => NAV.map((n) => '<a href="' + n[1] + '" class="' + (n[0] === page ? 'on' : '') + '" data-nav="' + n[0] + '"' + (n[0] === page ? ' aria-current="page"' : '') + '>' + L.icon(n[2]) + '<span>' + n[3] + '</span></a>').join('');
    const hdr = '<header class="appbar"><a class="brand" href="' + (minimal ? '#' : '/') + '"><span class="brand-logo">' + L.icon('sprout') + '</span><span class="brand-t"><b>Lisa<span class="c-acc">Pro</span></b><span id="lgxDev">LuminaGrowX</span></span></a><span class="sp"></span>' +
      (minimal ? '' : '<nav class="topnav" aria-label="Hauptnavigation">' + nav() + '</nav>') +
      '<span class="conn wait" id="lgxConn" title="Verbindung zum Gerät"><i></i><span>Verbinde…</span></span></header>';
    D.body.insertAdjacentHTML('afterbegin', hdr);
    const foot = D.createElement('footer');
    foot.className = 'foot';
    foot.innerHTML = '<span>© 2026 Martin Teske · <b>LuminaGrowX</b> für die LisaPro Growbox · <a href="https://github.com/SleXx88/LuminaGrowX" target="_blank" rel="noopener">GitHub</a></span>' +
      '<button type="button" id="lgxLegal">Lizenzen &amp; Rechtliches</button><button type="button" id="lgxTheme">Design wechseln</button><span id="lgxFw" class="mono"></span><span id="lgxAp" class="mono"></span>';
    D.body.appendChild(foot);
    if (!minimal) { const tb = D.createElement('nav'); tb.className = 'tabbar'; tb.setAttribute('aria-label', 'Navigation'); tb.innerHTML = nav(); D.body.appendChild(tb); }
    else D.body.classList.add('no-tabbar');
    byId('lgxLegal').onclick = L.legal;
    byId('lgxTheme').onclick = () => L.setTheme(D.documentElement.dataset.theme === 'light' ? 'dark' : 'light');
  }
  function updateShell(s) {
    // Untertitel: eigener Gerätename, sonst Produktname (kein doppeltes „LisaPro“)
    if (s.device_name) L.set('lgxDev', /^lisapro$/i.test(s.device_name) ? 'LuminaGrowX' : s.device_name);
    if (s.fw) L.set('lgxFw', s.fw);
    L.set('lgxAp', s.ap && s.ap.ssid ? 'Hotspot: ' + s.ap.ssid + (s.ap.ip ? ' @ ' + s.ap.ip : '') : '');
    const upd = !!(s.update && s.update.has_update);
    $$('[data-nav=update]').forEach((a) => { let b = $('.dot-badge', a); if (upd && !b) a.insertAdjacentHTML('beforeend', '<i class="dot-badge" title="Update verfügbar"></i>'); if (!upd && b) b.remove(); });
  }
  function setConn(st, txt) {
    const c = byId('lgxConn');
    if (!c) return;
    c.className = 'conn ' + st;
    L.set($('span', c), txt || { live: 'Live', wait: 'Verbinde…', off: 'Offline' }[st]);
    c.title = st === 'live' ? 'Live-Verbindung aktiv – Werte aktualisieren sich automatisch' : st === 'off' ? 'Keine Verbindung zum Gerät – neuer Versuch läuft' : 'Verbindung wird aufgebaut';
  }
  L.setConn = setConn;

  /* ── Live-Status: WebSocket mit Rückfall auf Abfrage ────────────── */
  const live = { subs: [], last: null, ws: null, retry: 0, t: null, wd: null, lastMsg: 0, on: true };
  L.onStatus = (fn) => { live.subs.push(fn); if (live.last) fn(live.last); };
  L.status = () => live.last;
  function emit(s) {
    live.last = s;
    updateShell(s);
    live.subs.forEach((f) => { try { f(s); } catch (e) { console.error(e); } });
  }
  L.refresh = () => L.get('/api/status').then((s) => { emit(s); return true; }).catch(() => false);
  function wsUrl() { return (BASE ? BASE.replace(/^http/, 'ws') : (location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host) + '/ws'; }
  function connect() {
    clearTimeout(live.t);
    if (!live.on || D.hidden || live.ws) return;
    let ws;
    try { ws = new WebSocket(wsUrl()); } catch (e) { return retry(); }
    live.ws = ws;
    if (live.retry < 2) setConn('wait');
    const to = setTimeout(() => { if (ws.readyState !== 1) ws.close(); }, 6000);
    ws.onopen = () => { clearTimeout(to); live.retry = 0; live.lastMsg = Date.now(); setConn('live'); };
    ws.onmessage = (ev) => { live.lastMsg = Date.now(); let j; try { j = JSON.parse(ev.data); } catch (e) { return; } emit(j); };
    ws.onclose = () => { clearTimeout(to); if (live.ws === ws) { live.ws = null; retry(); } };
    ws.onerror = () => { try { ws.close(); } catch (e) { /* egal */ } };
  }
  function retry() {
    clearTimeout(live.t);
    if (!live.on || D.hidden) return;
    const d = Math.min(10000, 800 * Math.pow(2, live.retry++));
    // Ab dem 2. Fehlversuch Werte per Abfrage frisch halten (z.B. Proxy ohne WebSocket)
    if (live.retry >= 2) L.refresh().then((okk) => { if (!live.ws || live.ws.readyState !== 1) setConn(okk ? 'live' : 'off', okk ? 'Live' : undefined); });
    else setConn('wait');
    live.t = setTimeout(connect, d);
  }
  // Wachhund: Server sendet alle 2 s – bleibt es still, ist die Verbindung tot
  setInterval(() => { if (live.ws && live.ws.readyState === 1 && Date.now() - live.lastMsg > 9000) live.ws.close(); }, 3000);
  // Hintergrund-Tab: Verbindung schließen (entlastet den ESP32), bei Rückkehr sofort neu
  D.addEventListener('visibilitychange', () => {
    if (D.hidden) { clearTimeout(live.t); if (live.ws) { const w = live.ws; live.ws = null; w.onclose = null; w.close(); } }
    else { live.retry = 0; connect(); }
  });
  L.liveStop = () => { live.on = false; clearTimeout(live.t); if (live.ws) { const w = live.ws; live.ws = null; w.onclose = null; w.close(); } };
  L.liveStart = () => { live.on = true; live.retry = 0; connect(); };

  /* ── Start ──────────────────────────────────────────────────────── */
  function boot() {
    injectSprite();
    shell();
    L.enhance(D);
    // Der Server schickt beim WS-Verbindungsaufbau sofort den Status – kein zusätzlicher Abruf nötig
    if (D.body.dataset.live !== '0') connect(); else setConn('live', 'Bereit');
    if (W.pageInit) W.pageInit();
  }
  if (D.readyState === 'loading') D.addEventListener('DOMContentLoaded', boot); else boot();
})();
