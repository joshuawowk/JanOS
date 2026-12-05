# RESUME — Sentinel offensive-security roadmap thread

This is the dedicated Sentinel **offensive-security** thread (runs on Opus 4.8 because the
offensive content trips a safety switch on other models). It owns the PUBLIC security repos only —
the coordinator never reads them: **sentinel-div, sentinel-evilduck, M5MonsterC5-Tab5, GhostESP,
sentinel-wifimon, flock-you**, and **joshuawowk/janos** (the ESP32-C5 radio firmware / "JanOS",
a MIT fork of C5Lab/projectZero). Security roadmap artifact: https://claude.ai/artifact/MFPnxeZckWiSP4nocEtCmq

---

## OPEN / IN PROGRESS

### JanOS first merged-image release — `joshuawowk/janos` PR #5 (NEEDS JOSH)
- Branch `claude/project-thread-1txdf9`. Adds a **`Build single-file merged image`** step to BOTH
  release workflows (`esp32c5-build-master.yml`, `esp32c5-build-release-no-discord.yml`):
  `esptool merge-bin --flash-size keep` over bootloader@0x2000 + partition-table@0x8000 +
  app(ota_0)@0x20000 → one whole-flash image flashable at **0x0** (~2.4 MB, not padded to 8 MB),
  published as **`janos-merged.bin`** (stable name for the Sentinel C5 catalog) +
  `janos-<ver>-merged.bin` + `SHA256SUMS.txt`. Also made the Release job run when firmware builds
  even if the Flipper-FAP job fails (FAP assets already optional). Verified locally (esptool 5.7.0):
  magic 0xE9@0x2000, 0xAA50@0x8000, 0xE9@0x20000.
- **BLOCKER: GitHub Actions is DISABLED on the fork** (GitHub's default for forks — that is why
  merges #1/#2 to main cut no release; 0 runs, 0 releases). The container cannot flip this
  (actions/permissions API proxy-blocked). **To finish:** Josh enables Actions (repo
  Settings → Actions → General), then merge PR #5 to `main` → CI cuts **v1.7.6** (push-to-main =
  release via `gh release create --target $SHA`; NO tag push needed, so container-friendly). Then
  confirm with `gh api repos/joshuawowk/janos/releases` and tell the C5 firmware-manager thread the
  published tag + asset digest.
- **Downstream is already wired and waiting**: launcher `sentinel-bootloader` #131 (ships in
  launcher **v0.1.17**) + `sentinel-components` **v0.19.0** have `janos` / `janos-merged.bin` built
  in, self-updating. The whole C5 auto-provision switch is live but **dormant until this release
  publishes**.

### RF variant `janos-rf` — BLOCKED on licensing
- Its source, `elpadrino26/janosrf-web-flasher`, has **no license** (all-rights-reserved) → cannot be
  re-hosted without the author's permission. Not deliverable. Needs author permission or a clean-room
  path (flag Josh).

---

## DONE THIS SESSION
- **M5MonsterC5-Tab5 v1.5.10 published**: revived the stale `feat/radio-apps-port` branch (PR #30,
  merged) → bumped `JANOS_TAB_VERSION` → PR #31 → v1.5.10 (responsive Radios/Detectors submenu grid
  for landscape, plus proto-module wiring docs).
- **sentinel-evilduck v0.2.3 published** (Josh pushed the tag; container can't push tags).
- **GhostESP GPL decision**: ships as a **free, optional launcher add-on**, GPL-3.0, never bundled
  into the MIT/PolyForm sold image (chain-loaded as its own image — not a combined work). Closes
  security-roadmap open question Q9. No code change needed.
- **sentinel-div / sentinel-evilduck**: copyright-name fix to legal "Joshua Wowk" merged.

## KEY FACTS / LEARNED (full detail in project memory)
- **Release mechanisms per repo**: GhostESP & MonsterC5 `merge-to-main == firmware publish` (NEVER
  auto-merge without Josh's explicit OK); sentinel-div/evilduck release on a `v*` **tag push** (the
  container CANNOT push tags → Josh pushes from his machine); JanOS releases on **push-to-main** (no
  tag), but Actions is off on the fork.
- **Tab5 NEVER flashes the C5** — JanOS self-OTAs; the Tab5 only sends UART commands. C5 merged-image
  layout: bootloader@0x2000, partition-table@0x8000, app ota_0@0x20000, flashable at 0x0;
  `oui_wifi.bin` is embedded in the app (not a separate partition).
- **Container GitHub limits**: `POST .../releases` 403; tag push 403; `actions/{permissions,runs,
  workflows}` proxy-blocked. Use `gh api` (REST) for pulls/issues; `subscribe_pr_activity` works.
- **Licenses**: projectZero/JanOS = MIT; janosrf (RF) = unlicensed; GhostESP = GPL-3.0; MonsterC5 = MIT.

## PLAN / NEXT STEPS
1. Josh enables Actions on the `joshuawowk/janos` fork.
2. Merge PR #5 → CI cuts **v1.7.6** with `janos-merged.bin` + SHA-256.
3. Confirm the release and notify the C5 firmware-manager thread (repo + asset + digest).
4. (Later) `janos-rf`: resolve RF-source licensing before any re-host.

## PROJECT MEMORY (where a future session picks this up)
`/channel_private/`: `janos-release-and-catalog.md`, `security-repos-release-mechanisms.md`,
`monsterc5-janos-architecture.md`, `ghostesp-gpl-constraint.md`, `github-access-scope-and-pr-watch.md`,
`sentinel-offensive-model-split.md`, `sentinel-offensive-licensing-and-public.md`.

_Last updated 2026-12-05 by the offensive-security thread (session 01Bv3d1fyn9KDbShYGSidctu)._
