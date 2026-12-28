---
version: alpha
name: AIoScout-design-guideline
description: AIoScout's design language — a Physical AI education platform whose surface is a warm near-white canvas with deep charcoal text, punctuated by a vibrant orange (the light-mode brand mark, primary-button hover, and highlight accent) and a distinctive purple (the dark-mode brand mark and technical-label eyebrow), paired with a clean geometric sans (Inter) at generous display sizes for an editorial-tech feel. Covers the marketing site and the desktop app, including its dark-mode palette.
---

# AIoScout Design — Single Source of Truth

**Status:** LOCKED — 2026-11-17
**Reference implementation:** `AIoScout_UI_Shell.html`
**Merged source:** `/Users/koil/Downloads/DESIGN.md` (AIoScout design guideline, v alpha)
**Integration targets:** `AItraining/app.py`, `AItraining/record_controller.py`, `AItraining/desktop_launcher.py`

This document is normative. The shell is the visual reference for the desktop product; the existing AIoScout brand guideline governs marketing and print. Where a rule differs by medium, the **Media split** below decides. Any deviation — visual, copy, interaction, hosting, or data contract — requires an explicit, dated revision here first.

---

## 0. Authority, sources, and media split

### 0.1 Precedence

1. **`design.md` (this file)** — authoritative for visual tokens, copy policy, 4-stage task segregation, interaction contracts, and desktop hosting.
2. **`AIoScout_UI_Shell.html`** — reference implementation of the locked desktop UI. Keep it consistent with this file.
3. **`app.py` / `record_controller.py`** — must expose the routes, payloads, and defaults required for every shell control to be real. A backend value that disagrees with a locked UI rule is a backend defect.
4. **Existing brand guideline** — its marketing/print rules are preserved here; where it conflicts with a locked desktop rule, the medium scopes the rule (see 0.2).
5. **No silent drift.** Change this file in the same change set as the shell/Python change. Do not delete a valid rule; supersede it explicitly with a dated line.

### 0.2 Media split (do not blend)

| Medium | Shape | Type | Motion | Scope |
|---|---|---|---|---|
| **Desktop product UI** (`AIoScout_UI_Shell.html`) | `0px` radius everywhere (brand SVG art excepted); 1px borders; no shadows/gradients | Inter + mono; 10px mono floor, 13px UI floor, 28px button minimum | 150ms hover; 260ms theme transition inside 280ms window | This document, §2 |
| **Marketing site** | `0px` product-style rectangles per existing guideline; 1320px content rail; 96px sticky nav | Inter display scale 72/48/32/20/18/16/14/12 | 180ms button hover with `translateY(-1px)` per existing guideline | §3 |
| **Print / collateral** | Round-cornered decorative elements are sanctioned; product UI remains `0px` | Circe Rounded Bold headings; Inter/Helvetica Latin; HuiwenHKHei Chinese; max 3 typefaces | N/A | §4 |

**Rounded for collateral, `0px` for product UI. Never blend the two.** The desktop shell must not adopt print rounding; the marketing site must not adopt the shell’s dense 10px mono control type.

---

## 1. Brand Foundation (all media)

### 1.1 Brand idea

AIoScout is a Physical AI education platform. The brand mark is a single-path geometric badge — a rounded square framing a magnifying-glass scout in a running pose: a scout exploring the world of AIoT, “finding their possibilities inside this interesting world.” Collateral tagline: **“Discover, learn, Scout ahead.”**

The visual system is editorial-tech: a warm near-white canvas, deep charcoal text, a vibrant orange that anchors the light theme, and a distinctive purple that serves the dark-mode mark and the technical eyebrow. Decoration is product imagery (hardware SVG illustrations, dashboards, camera/plate scenes), never atmospheric gradients.

### 1.2 Palette (screen)

Light (`:root`, `html[data-theme="light"]`):

| Token | Value | Use |
|---|---|---|
| `--primary` | `#000000` | structural rules, primary buttons, active tabs |
| `--on-primary` | `#ffffff` | text/icons on primary |
| `--ink` | `#1a1c1c` | primary text |
| `--body` | `#525252` | secondary text |
| `--mute` | `#5e5e5e` | metadata, disabled, hints |
| `--mute-warm` | `#78716c` | footer nav, uppercase copyright |
| `--subtle` | `#a8a29e` | quietest text; inactive nav |
| `--hairline` | `#d8d9d8` | default borders |
| `--rule` | `#e2e2e2` | internal dividers |
| `--canvas` | `#ffffff` | cards/panels/nav/footer |
| `--canvas-soft` | `#f9f9f8` | page background |
| `--panel` | `#f3f4f3` | alternate band/disabled surface |
| `--accent-orange` | `#f58331` | active/focus/selection, capture, crop brackets, light brand mark |
| `--accent-purple` | `#5b5ba8` | eyebrow/technical label; dark brand mark canonical |
| `--success` | `#1f8a4c` | success/ready/match |
| `--danger` | `#b3261e` | destructive/reject |
| `--link` | `#000000` | inline links, underlined on hover |

Dark (`@media (prefers-color-scheme: dark)`, `html[data-theme="dark"]`):

| Token | Value |
|---|---|
| `--primary` | `#ffffff` |
| `--on-primary` | `#000000` |
| `--ink` | `#f2f2f0` |
| `--body` | `#b6b6b2` |
| `--mute` | `#8f8f8a` |
| `--hairline` | `#33363a` |
| `--rule` | `#2a2d31` |
| `--canvas` | `#191b1e` |
| `--canvas-soft` | `#101214` |
| `--panel` | `#222529` (desktop extension; existing dark guideline defines no panel token) |
| `--accent-orange` | `#f58331` |
| `--accent-purple` | `#9a9ade` |
| `--success` | `#56c98a` |
| `--danger` | `#f08a80` |

**Fixed identity colors:**
- Orange is always `#f58331` in both themes — the continuity cue.
- Light-mode brand mark `#f58331`; dark-mode brand mark `#9a9ade` (lightened purple, not raw `#5b5ba8`, for contrast on `#101214`).
- Eyebrow purple `#5b5ba8` in light mode, `#9a9ade` in dark mode.
- Light success `#1f8a4c`; dark accessible success `#56c98a`.
- Do not introduce additional accent colors, gradients, or tinted text colors.

### 1.3 Brand mark & logo

- Asset: `assets/logo.svg`; single-path geometric badge with `fill="currentColor"`; render via CSS mask (`mask-image` + `background-color: var(--logo-color)`) so one asset serves both themes.
- Always one-color solid; never multi-color, outlined, gradient, or opacity-treated.
- **Light mode:** orange `#f58331`. **Dark mode:** purple `#9a9ade` in-app; canonical brand purple remains `#5b5ba8`.
- **Lockup:** 28px mark + “AIoScout” wordmark (Inter 800, capital A · I · S) at 10px gap. Site wordmark 20px / 800 / `0.05em`; app topbar 17px / 800 / `-0.01em`.
- **Reversed collateral:** on saturated brand fields, mark and wordmark reverse to **white** — white-on-orange and white-on-purple are the two sanctioned reversals. On brand fields the mark is always white, never swapped between brand colors.
- **Desktop Launcher exception:** the 46×46px Launcher brand mark is the sole rounded product-UI visual; its rounding comes from the SVG path geometry, never CSS `border-radius`.
- Rules: color the mark orange in light and purple in dark; never black/white in the app; no shadows; no busy photography without a solid band.

### 1.4 Dark-mode principles

- Invert surfaces and text; keep geometry. Spacing, `0px` radius, and the no-shadow rule carry over unchanged.
- Orange does not shift; purple lightens (`#5b5ba8` → `#9a9ade`) instead of darkening.
- Do not hand-pick dark values per screen; use the token set above.
- Marketing site is light-only; desktop app follows `prefers-color-scheme` and/or the explicit theme toggle.

### 1.5 Typography (brand)

**Screen product:** Inter for all UI; Arial/sans fallback. Mono stack for technical labels: `SFMono-Regular, Cascadia Mono, JetBrains Mono, Consolas, Liberation Mono, monospace`.

**Desktop product UI floors (locked):**
- No text below **10px**; zero 8px/9px micro-fonts.
- Monospace metadata floor **10px**.
- UI body/helper/primary-button text floor **13px**; compact mono control labels may be 10–12px.
- Button height minimum **28px** (icon-only controls use a 28px square hit box).
- Eyebrows: uppercase, 700, letter-spaced (`~0.17em`), purple.
- Class names/titles: 800, tight tracking (`-.02em` to `-.045em`).

**Marketing and print** preserve the existing hierarchy in §3 and §4 (72/48/32/20/18/16/14/12; Circe/Inter/Helvetica/Huiwen). The 12px marketing caption/CTA and 180ms `translateY(-1px)` hover are marketing-only exceptions, not valid in the desktop product UI.

### 1.6 Elevation & depth

- **No drop shadows, no elevation, no gradients in any screen product.**
- Depth comes from surface alternation (`--canvas-soft` → `--canvas` → `--panel`) and 1px rules.
- Cards are not elevated; they are distinguished by background and border.
- Print collateral follows the separate print guideline (§4); screen-style gradients remain forbidden.

### 1.7 Shape language

- **Desktop product UI:** `border-radius: 0px !important` on every element, pseudo-element, input, select, button, modal, card, chip, and panel. The only rounded visual is the 46×46px Launcher brand SVG artwork.
- **Marketing:** rectangular `0px` components per the existing site guideline; the `rounded.sm`/`md`/`lg`/`xl` scale is not used for product UI.
- **Print/collateral:** round-cornered decorative elements are recommended and match Circe Rounded / the logotype. This is a deliberate media split; never import print rounding into the app.

**Rounded scale (preserved token set):** `none` 0px · `sm` 4px · `md` 8px · `lg` 12px · `xl` 16px · `full` 9999px. Product UI and marketing surfaces use `none`; `sm`–`xl` are reserved for print/collateral decoration; `full` is reserved for future pill shapes and is not currently used.

---

## 2. Desktop Product UI — LOCKED

This section governs `AIoScout_UI_Shell.html` and the Python host.

### 2.1 Visual & typography locks

- Global `border-radius: 0px !important`; only the 46×46px Launcher brand SVG is rounded (via path geometry).
- Zero `box-shadow`; zero CSS gradients.
- Crisp `1px` borders using `--primary` (structural), `--hairline` (default), `--rule` (internal). Selection/focus may use a 2px accent outline for accessibility, never decoration.
- Palette: use §1.2 exactly; orange `#f58331`, eyebrow purple `#5b5ba8` / `#9a9ade`, success `#1f8a4c` / `#56c98a`, dark brand `#9a9ade`.
- Theme transition: `html.theme-switching` applies a **260ms** scoped transition (`cubic-bezier(0.22, 1, 0.36, 1)`) to background/color/border/fill/stroke; the class exists only for the **280ms** theme-toggle window. Normal hover is **150ms**.
- Typography floors: 10px mono, 13px UI, 28px button minimum, zero <10px.
- Zero user-facing `"IMX219"`; describe the camera as ESP32-P4 / P4 Serial / Device / Webcam.
- `"160 × 160"` is the default for `image`. `"96 × 96"` appears **only** as the secondary `<option>` in the top `Input size` select and `Project Settings`; no other surface may show 96×96.
- OCR shows fixed `28 × 28`; `sign_ocr` shows fixed `3 × 28 × 28`.
- Channel strings are exact: `RGB · 3-ch`, `Gray · 1-ch`; selects use `appearance:none`, zero radius, custom SVG caret, `padding-right:24px`, and enough min-width to never truncate.
- Gatekeeper verdict: `YES — WHITELIST MATCH` / `NO — REJECTED`.

### 2.2 Copy & readability policy (preserve helpful text)

- **Do not remove existing clear labels, helper descriptions, workflow notes, or student-friendly hints for minimalism.**
- Preserve examples: launcher architecture/workflow notes; Project Settings folder descriptions (`exports/`, `backup/`); collect source hints; plate-whitelist hints; train field `?` help and recommendations; edit readout shortcuts; preview OOD/gatekeeper details; export file lists.
- New copy may be added. If existing copy is factually wrong, fix it; do not delete it.
- Plain, student-friendly English; explicit units (`px`, `ms`, `%`, `0–255`, `50–255`).
- **Unified tooltips:** all `[data-tooltip]` hints show after **2000ms stationary hover**; hide at **0ms** on pointer leave, scroll (capture phase), `pointerdown`, and focus loss. Keyboard focus may show immediately. Tooltips are viewport-clamped, `white-space: pre-line`, never clipped. Native `title` may remain only as a truncation fallback and must not duplicate the tooltip.
- **2026-12-03 supersession — tooltip timing:** hints now appear after **150 ms** hover (beginner workflows need instant explanations), may carry inline `<b>`/`<strong>` keyword emphasis, and wrap at **320 px**. They still hide instantly on pointer leave, scroll, pointer down, and focus loss; every other tooltip rule above stands.
- **No dead/mock-only controls.** Every button, menu item, and shortcut must produce a real state transition; during integration it maps to a real route/worker. Disabled controls explain why in a tooltip or adjacent help.
- Destructive actions require confirmation naming the object and consequence.

### 2.3 4-stage orthogonal architecture

```
01 COLLECT  ➔  02 EDIT  ➔  03 TRAIN  ➔  04 PREVIEW
```

| Stage | Owns | Must not do |
|---|---|---|
| **01 COLLECT** | Class/plate creation, class rename/delete/reorder, sample capture/import/delete/clear, EMNIST seed, `_background` OCR toggle, sign whitelist add/remove/edit, capture source selection | No threshold tuning, training, or export |
| **02 EDIT** | Per-sample/class ROI, **Dark Thr 0–255**, **Lum Thr 50–255**, Save/Apply, sample gallery selection/delete | No class/plate add/rename/delete/reorder, training, or export |
| **03 TRAIN** | Hyperparameters, dataset balance audit, pipeline summary, Train/Cancel, progress, KPIs, **Confusion Matrix**, per-class warnings | No class/plate mutation, sample capture/import/delete, or preview export |
| **04 PREVIEW** | Live/upload/device inference, HUD toggles, OOD controls, sign slot WANT/READ/verdict, **`./exports/`** and export actions | No class/plate mutation, sample editing, or training |

- Stage tabs are always present in order with indices `01`–`04`; switching never destroys project state.
- `02 EDIT` is a read-only class selector; class identity changes only in `01 COLLECT`. `03 TRAIN` may jump to a weak class in Edit but cannot mutate the class list.
- Pipeline summary and exact tensor shape live in `03 TRAIN`: image `160 × 160 × 3` (or `× 1` Gray) default, `96 × 96` only via the secondary option; OCR `28 × 28 × 1`; sign `3 × 28 × 28 × 1`.
- Keyboard: `⌘1`–`⌘4` stages, `⌘K` palette, Space capture, edit `←/→` sample `↑/↓` class `S` save `D` delete, preview HUD/export controls. Menu, palette, and native menu dispatch the same command ids.
- Bottom tab subtitles reflect counts/dirty/stale/trained state.

### 2.4 Hosting & performance contract

- **Single origin:** one local `ThreadingHTTPServer` on `127.0.0.1:<free-port>` serves `/` (shell), `/assets/*`, and API routes (`/fs/*`, `/projects/*`, `/backup/*`, `/live/*`, `/preview/*`, `/train/*`, `/export/*`, `/shutdown`). No CORS, no cross-origin iframe, no Streamlit component iframe.
- **Direct `pywebview` window** loads the shell URL. `100vh`/flex/grid work because the shell is top-level. No `js_api` for data or layout.
- **`--legacy-ui`** keeps the Streamlit host as a one-release rollback path; it is not a parallel feature set.
- **Native menu:** `window.AIoScoutNativeMenu = { getMenuTemplate(), dispatch(id), setNativeMenuMounted(bool) }`. macOS builds a real `NSMenu` from the template and calls `dispatch(id)`; Windows keeps the in-app `[ ≡ ]` popover and calls `setNativeMenuMounted(false)`. Refresh enabled states on project/stage changes. No native-only or web-only commands.
- **File browser:** `#fsBrowserModal` uses `/fs/drives`, `/fs/list`, `/fs/mkdir`, `/fs/validate`, `/fs/file`. No main-thread Base64 for local paths; use `/samples/import_paths` and `/preview/upload_path` after validation. Canonicalize paths, reject `..`/symlink escapes, restrict roots, cap size/type.
- **Streaming:** live frames are JPEG stills or an MJPEG stream (`/live/frame` or `/live/mjpeg`), consumed by `<img>`/canvas. No per-frame Base64 JSON live loop. Exactly one active webcam/serial worker; page/source switches close or pause the inactive worker.
- **30s serial port cache:** enumerate at most once per 30 seconds; the rescan button shows the remaining window and never starts a parallel enumeration.
- **Patch-only rendering:** update nodes/classes for progress/counts/thresholds/frames; do not rebuild the page per tick.
- **No layout hacks:** no iframe-height sync, no 2000px scroll workarounds, no `request_reflow` RPC.
- **Shutdown:** window close calls `/shutdown` or the controller release path, releasing camera/serial/server. Bind localhost only; project saves atomic; backups/exports write temp then rename.

### 2.5 Python integration contract

| UI object | Required backend shape |
|---|---|
| Class list | ordered names, counts, `sample_previews[class]=[{src,filename}]`, optional processed previews |
| Class/sample preprocess | `mode`, `manual_roi` `[x1,y1,x2,y2]`, `bg_dark_thresh` **0–255**, `bg_lum_thresh` **50–255**, OCR `ink_polarity`/`glyph_convention`/`glyph_segment` |
| Train config | one canonical object; map UI `batch`/`lr`/`val` to flat trainer fields without dropping fields |
| Sign whitelist | ordered `sign_sequences` + primary `sign_sequence`; classes are the union of characters |
| Training status | running/done/progress/message/error/result, class accuracies, warnings, history, confusion matrix, tensor shape, TFLite size, latency, cancelled |
| Preview | labels/probs/top label/prob/OOD/sign_pct/max_prob/entropy; sign `slots`, `slot_images_b64`, `match`, `match_text`, `sign_box`; processed/crop/full images |
| Export | `.tflite`, `model_settings.h/.cpp`, `model_resolver.h`, `labels.txt`, model data sources, runtime OOD/threshold/sign constants |

**Locked defaults/ranges:** image `160 × 160` default (`96 × 96` secondary only); OCR `28 × 28`; sign `3 × 28 × 28`; edit Dark **0–255**, Lum **50–255**; image channels `RGB · 3-ch` / `Gray · 1-ch`; OOD `ood_max_prob` (also sign per-slot floor), `ood_entropy_max`, `ood_sign_min`, `ood_sign_max`; reading order persisted and stamped into export.

**Required backend additions for zero mocked controls:** `/fs/*` + `/fs/file`; `/projects/recent`; `/backup/list|restore|restore_class` + `<workspace>/backup/`; `/train/cancel`; epoch history; confusion matrix; tensor shape; TFLite size; latency; per-class warnings; path ingestion; single-active-stream control; dataset-dirty/model-source state; `/shutdown`.

**Acceptance gate:** every visible control updates/persists state; locked copy/tooltips pass audit; save/reopen round-trips identical state; no <10px text, non-zero radius, shadow/gradient, or dead control; macOS NSMenu and Windows popover expose identical commands; single-stream and 30s port-cache verified with hot-plug.

---

## 3. Marketing Site (existing guideline preserved)

### 3.1 Layout & spacing

- Base unit 4px; spacing tokens: `xs` 8, `sm` 12, `md` 16, `lg` 24, `xl` 32, `2xl` 40, `3xl` 48, `4xl` 64, `5xl` 96, `6xl` 128, `section` 192px.
- Content max-width ~1320px, centered; section backgrounds full-width; feature sections 48px vertical + 128px horizontal; hero 96px vertical + 64px horizontal; cards 48px horizontal + 64px vertical; nav 24px vertical + 64px horizontal.
- Grid: alternating 2-column feature rows; curriculum 2-column Junior/Senior; team 3-up; business model 3-up; timeline 4-step vertical.
- Responsive: mobile <768, tablet 768–1024, desktop 1024–1440, wide >1440. Nav collapses to hamburger; feature rows stack; team 3→2→1; business 3→1; hero headline scales.

### 3.2 Type hierarchy (marketing)

| Token | Size | Weight | Line height | Letter spacing | Use |
|---|---|---|---|---|---|
| display-hero | 72px | 800 | 79.2px | -2.88px | hero only |
| display-lg | 48px | 600 | 57.6px | -0.96px | section headlines |
| display-md | 32px | 600 | 41.6px | 0 | sub-section headlines |
| display-sm | 20px | 400 | 28px | 0 | names/card titles |
| body-lg | 18px | 400 | 28.8px | 0 | default body |
| body-md | 16px | 400 | 24px | 0 | secondary body |
| body-sm | 14px | 400 | 20px | 0 | small body |
| caption-uppercase | 12px | 700 | 16px | 0 | nav links/upper labels |
| label-subtitle | 14.4px | 700 | 23.04px | 0.72px | purple module eyebrow |
| label-small | 12px | 700 | 16.8px | 1.2px | curriculum step titles |
| cta-button | 12px | 700 | 16px | 0 | marketing buttons |

Principles: hero 72/800 only once; section headlines 48/600; purple + uppercase for technical labels; wide tracking for small labels; sentence-case content headlines; screen marketing is Inter-only.

### 3.3 Marketing components

- **nav-bar:** canvas, ink, 96px min-height, padding 24/64, 1px primary bottom border, sticky top 0; logo left, uppercase 12px links right.
- **nav-link:** subtle text, `caption-uppercase` (12px/700), padding `0 0 6px`; active link uses ink text plus a 1px ink bottom border.
- **nav-logo:** 28px mark + 10px gap + wordmark 20px/800/0.05em (app topbar 17px/800/-0.01em).
- **button-primary:** black canvas/white text, 12px/700, padding 15×32, 0px radius, 1px primary border, ~48px tall; hover/focus orange background/border, 180ms, `translateY(-1px)`. (Marketing only.)
- **button-outline:** canvas/ink, 15×32, 0px, 1px primary; hover inverts to primary/on-primary.
- **button-outline-sm:** 9×17, 36px min-height, weight 400, 1px primary.
- **card-feature / card-team:** canvas-soft/canvas, ink, padding 48/64, 0px.
- **label-purple:** accent-purple, 14.4/700/0.72px, module subtitles only.
- **label-dark:** ink, 12/700/1.2px, curriculum step titles.
- **hero-section:** canvas-soft, padding 96/64, min-height `calc(100vh - 96px)`, max-width 1320, centered, display-hero + body-lg + primary CTA; includes an inline “Get started” link anchoring to the solution section.
- **feature-row / feature-row-reverse:** alternating canvas-soft/canvas, padding 48/128, max-width 1320, row/row-reverse, left-aligned except hero/section-wide headlines; each contains a section number (`01`, `02`, …), display-lg headline, body copy, purple module subtitle, and a module list.
- **section--panel:** canvas variant for alternation.
- **carousel-section:** prev/next, image, dots; labels mute/caption-uppercase.
- **timeline-section:** 4-phase vertical timeline with `Phase 01`–`Phase 04` labels, display-md headlines, body-lg descriptions, and dates.
- **business-model-row:** 3 cards (Hardware Acquisition, Platform Subscription, Content Ecosystem), display-sm titles.
- **team-section:** 3 cards, photo, display-sm name, body-lg description, optional Academic Profile link.
- **footer:** canvas, ink, padding 48/64.

### 3.4 Marketing rules

- Primary CTA is black; orange is brand mark/hover/highlight, never a resting CTA.
- Purple is the technical eyebrow / dark brand mark; never body text or headings.
- 0px product rectangles; no shadows/elevation; alternate canvas-soft/canvas.
- No additional accent colors; no gradients; no atmospheric decoration; hardware SVG illustrations carry visual interest.
- Sentence-case content headlines; uppercase only nav and small technical labels.
- Brand name always capitalizes A, I, S; never lowercase.
- Photography geometry: hardware illustrations are flat SVG with no shadows; dashboard mockups are flat SVG; team photos are square/rectangular with no rounded corners; carousel images are rectangular and full-width within their container.

---

## 4. Print & Brand Collateral (existing guideline preserved)

### 4.1 Print palette

Source: `EduTechExpo/poster/Brand Guidelines.ai` (Adobe Illustrator).

| Color | HEX | CMYK | Screen counterpart |
|---|---|---|---|
| Orange | `#f58331` | 0 / 59.77 / 91.02 / 0 | `--accent-orange` identical |
| Purple | `#5650ac` | 74.61 / 72.66 / 0 / 0 | close to screen `#5b5ba8` (slightly bluer) |
| Dark | `#272727` | 70.7 / 64.84 / 63.67 / 68.36 | print body black, softer than ink `#1a1c1c` |
| Rich black | `#231f20` | 0 / 0 / 0 / 100 | deepest large fields |
| Gray | `#d8d9d8` | 14.06 / 10.55 / 10.34 / 0 | `--hairline` identical |
| White | `#ffffff` | 0 / 0 / 0 / 0 | `--canvas` |

- These colors may color text; no other colors may appear in text or logos.
- Main layout colors may shift hue/saturation for contrast.
- **Known discrepancies:** the poster PDF prints `#f58331` under the purple swatch (copy-paste slip; the swatch actually renders `#5650ac`). Print purple `#5650ac` ≠ screen `#5b5ba8`. Treat orange `#f58331` as exact everywhere; confirm one canonical purple with branding.

### 4.2 Print typography & licenses

- Headings/brand name: **Circe Rounded — Bold** (round terminals match the logotype).
- Latin: **Inter** (Regular/Medium); **Helvetica** (Regular) as print alternative.
- Chinese: **匯文港黑 HuiwenHKHei**; pair with Helvetica/Inter for mixed-language pieces.
- At most **3 typefaces per piece**; check margin balance when mixing Chinese/English.
- Screen products stay Inter-only; Circe Rounded belongs to collateral, not UI.
- **Circe Rounded:** commercial (Paratype); installed locally for design but never commit/self-host; web use requires Adobe Fonts or purchased license; local stack `'Circe Rounded', 'Segoe UI', Inter, sans-serif`.
- **Inter:** SIL OFL; safe to self-host/bundle.
- **Helvetica:** OS-licensed; system stack; never upload the file.
- **HuiwenHKHei:** free for commercial use per designer; confirm license text before bundling; fallback `'HuiwenHKHei', '匯文港黑', 'PingFang HK', 'Noto Sans HK', 'Microsoft JhengHei'`.

### 4.3 Collateral shape & logo

- Round-cornered decorative elements are recommended for promotional material, point forms, and packaging; matches the logotype and Circe’s round edges.
- **Rounded for collateral, `0px` for product UI — do not blend.**
- Reversed logo: white mark on orange or purple brand fields.
- On busy photography, use a solid band behind the mark; no shadows.

---

## 5. Do's and Don'ts (consolidated)

### Do
- Use black `#000000` for the marketing primary CTA; white/black inversion for desktop primary.
- Render the logo orange in light and purple in dark; use `currentColor`/mask so one asset serves both.
- Use the dark token set; invert surfaces/text; keep geometry; orange holds, purple lightens to `#9a9ade`.
- Keep all product buttons/cards at `0px`; keep 1px borders; alternate canvas-soft/canvas for depth.
- Reserve purple for the technical eyebrow and dark brand mark.
- Preserve helpful UI labels/helpers/hints; use 150ms hover tooltips with immediate hide (superseded 2026-12-03; see §2.2).
- Use 160×160 default for image, 28×28 OCR, 3×28×28 sign; 96×96 only as the secondary option.
- Use JPEG/MJPEG streaming, one active worker, 30s serial cache, single-origin server.
- Never lowercase “AIoScout”; capitalize A · I · S.

### Don't
- Don’t add rounded corners, shadows, gradients, or elevation to product UI.
- Don’t use orange as a resting CTA background; it is brand/hover/active/highlight only.
- Don’t use purple for body text or headings; it is the eyebrow/dark mark.
- Don’t introduce new accent colors or tinted text.
- Don’t recolor the logo outside orange (light) / purple (dark) / white reversal on brand fields.
- Don’t fake dark mode by inverting tokens; use the dark set.
- Don’t blend print rounding with product UI; don’t use Circe/Helvetica/Huiwen in screen UI.
- Don’t use the 72px hero style outside the hero; don’t uppercase body/headings.
- Don’t centre-align feature section content; only the hero and section-wide headlines are centred. Feature content is left-aligned.
- Don’t remove helpful copy for minimalism; don’t ship <10px text, <13px UI prose, <28px buttons, dead controls, `"IMX219"`, or 96×96 outside the locked secondary options.
- Don’t use iframes/Streamlit height hacks, `js_api` for data/layout, per-frame Base64 live loops, or parallel camera enumerations.

---

## 6. Change Control & Acceptance

- This is the only normative design document. Do not create divergent “design notes.”
- A visual/copy/stage/hosting change requires: (1) a diff here, (2) the shell change, (3) the Python contract change or adapter, (4) a verification note against the acceptance gate.
- Do not delete a valid rule to make room; supersede explicitly with a dated line in the same section.
- Existing valid rules remain in place even when the shell adds implementation detail.

**Locked exceptions, by design:** the 46×46 Launcher brand SVG is the only rounded product-UI mark; the modal backdrop overlay is the only alpha surface; focus/selection outlines may be 2px for accessibility. Print collateral may use rounded decorative elements; marketing may use its 12px caption/CTA and 180ms `translateY(-1px)` hover. None of these exceptions may leak into the desktop product UI.
