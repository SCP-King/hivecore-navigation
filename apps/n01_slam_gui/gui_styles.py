CONSOLE_HEAD = """
    <style>
      body {
        background: radial-gradient(circle at 18% 0%, #0f1b33 0%, #070b14 55%, #05080f 100%);
        color: #e2e8f0;
      }
      .console-header {
        background: rgba(8, 13, 24, 0.92) !important;
        backdrop-filter: blur(12px);
        border-bottom: 1px solid rgba(148, 163, 184, 0.14);
      }
      .compact-card {
        background: rgba(12, 19, 34, 0.88) !important;
        border: 1px solid rgba(148, 163, 184, 0.14);
        border-radius: 12px;
        box-shadow: 0 8px 28px rgba(0, 0, 0, 0.32);
      }
      .sub-panel {
        background: rgba(8, 14, 26, 0.72);
        border: 1px solid rgba(148, 163, 184, 0.12);
        border-radius: 9px;
      }
      .section-pill {
        width: 3px;
        height: 14px;
        border-radius: 2px;
        background: linear-gradient(180deg, #22d3ee 0%, #3b82f6 100%);
        display: inline-block;
      }
      .status-grid {
        background: rgba(8, 13, 24, 0.65);
        border: 1px solid rgba(148, 163, 184, 0.10);
        border-radius: 9px;
        padding: 6px;
      }
      .kv-cell {
        background: rgba(15, 23, 42, 0.62);
        border: 1px solid rgba(148, 163, 184, 0.10);
        border-radius: 7px;
        padding: 5px 8px;
      }
      .map-stage {
        background: #080c14;
        border: 1px solid rgba(56, 189, 248, 0.22);
        border-radius: 12px;
        box-shadow: inset 0 0 24px rgba(0, 0, 0, 0.55), 0 6px 20px rgba(0, 0, 0, 0.35);
        display: flex;
        align-items: center;
        justify-content: center;
      }
      .map-stage img {
        /* NiceGUI interactive_image computes image_x = offsetX * naturalWidth / img.clientWidth.
           Keep <img> itself strictly 1:1 square (no object-fit: contain letterboxing inside <img>),
           centered by the flex .map-stage container, so map clicks map 1:1 to world coordinates. */
        width: auto !important;
        height: auto !important;
        max-width: 100%;
        max-height: 100%;
        aspect-ratio: 1 / 1;
        object-fit: fill;
        display: block;
        background: #080c14;
      }
      .console-tabs {
        background: rgba(11, 18, 32, 0.92);
        border: 1px solid rgba(148, 163, 184, 0.14);
        border-radius: 10px;
        padding: 2px;
      }
      .q-tab-panels { background: transparent !important; }
      .q-tab-panel { padding: 8px 0 0 0 !important; }
      .q-field--dense .q-field__control { min-height: 34px !important; }
      .q-btn { letter-spacing: 0; font-weight: 500; border-radius: 7px; }
      .compact-expansion {
        border: 1px solid rgba(148, 163, 184, 0.11);
        border-radius: 8px;
        background: rgba(9, 15, 28, 0.55);
      }
      .compact-expansion .q-item { min-height: 32px; padding: 3px 10px; font-size: 12px; }
    </style>
    """
