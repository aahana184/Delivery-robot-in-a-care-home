# Raw recordings and demonstration video

The complete local archive is preserved at:

```text
/Users/nurmuhdnazmi/Documents/uni/carehome-final-experiments-2026-12-06-993d4d3/evidence
```

This path is on Nur's collection machine. The repository contains compact evidence extracts; access to the external files is required for bag replay, full independent event reanalysis and video viewing. Fatima's evaluation bundle is now available through the shared folder below. The final presentation video is shared in its separate folder. Sharing of the original unedited screen recordings remains unverified.

| Asset | Path relative to the archive evidence root | Shared Drive link |
|---|---|---|
| Complete collection archive, including screen videos | `mission_01/` through `mission_06/` | TODO: upload and add shared folder URL |
| Six ROS recordings | `fatima_evaluation_bundle/mission_0N/bag/` inside the shared folder | [Shared evaluation bundle](https://drive.google.com/drive/folders/1uDUEXb_gT-157SY0VXne5-4Dr-lOzC_j?usp=sharing) |
| Six unedited screen recordings | `mission_0N/screen-original.mkv` | TODO: add original-videos folder URL |
| Final presentation MP4 (v2), 2 minutes 55 seconds | `demo/presentation-demo-v2.mp4` | [Watch final demonstration](https://drive.google.com/drive/folders/1njpYzDpGR9ENbQEY_7guJtXy0v-Zo7Ym?usp=sharing) |
| Earlier presentation edit (v1) | `demo/presentation-demo.mp4` | Retained locally; superseded by v2 |
| First successful unedited full demonstration | `mission_02/screen-original.mkv` | Retained locally; use the final presentation link above |
| Fatima's self-contained evaluation inputs | `fatima_evaluation_bundle/` | [Shared evaluation bundle](https://drive.google.com/drive/folders/1uDUEXb_gT-157SY0VXne5-4Dr-lOzC_j?usp=sharing) |

## Shared evaluation bundle contents

Open [the shared Missions folder](https://drive.google.com/drive/folders/1uDUEXb_gT-157SY0VXne5-4Dr-lOzC_j?usp=sharing), then enter `fatima_evaluation_bundle/`. Public folder listings were checked on 6 December 2026 and show:

- `mission_01/`–`mission_05/`: the five official attempts, including all three failures; the official success rate remains 2/5 (40%).
- `mission_06/`: the separately reported successful supplementary attempt, excluded from the original denominator.
- Each mission's `bag/bag_0.mcap` and `bag/metadata.yaml`, topic inventory, process/recording manifest, mission/delivery event records, audit, same-run `offline-alignment.json`, runtime evidence and result/action cross-checks.
- Fourteen available canonical occupancy-map stages in JSON/PGM/YAML. Actual accepted destination labels and label-selection/history records are present for missions 02–06; mission_01 received no labels.
- Package/per-mission `SHA256SUMS`, `README.md`, `evaluate_mapping.sh`, `frozen_commit.txt`, evaluation-only room bounds, and the `frozen_inputs/` and `provenance/` folders.

This check established visible folder/file availability; the uploaded payloads were not downloaded or independently rehashed. After downloading `fatima_evaluation_bundle/`, verify its own `SHA256SUMS` from that directory. It is an evaluation package, not the complete collection archive described above. This evaluation folder is separate from the [final demonstration folder](https://drive.google.com/drive/folders/1njpYzDpGR9ENbQEY_7guJtXy0v-Zo7Ym?usp=sharing), whose public listing contains `presentation-demo-v2.mp4`. Original unedited screen-recording sharing remains unverified.

`demo/mission_02-original.mkv` is a local hardlink to `mission_02/screen-original.mkv`; its bytes are identical and it need not be uploaded twice. Raw bags and canonical maps are also hard-linked into Fatima's bundle locally. A normal copy/upload produces complete files.

## Final presentation video

[Watch presentation-demo-v2.mp4 — 2 minutes 55 seconds](https://drive.google.com/drive/folders/1njpYzDpGR9ENbQEY_7guJtXy0v-Zo7Ym?usp=sharing). The exact local duration is 175.36 s, rounded to 2:55 for presentation. It is 1920×1080, 16:9, H.264/yuv420p at 25 fps, with a title card, enlarged map, accepted room-position overlays, robot annotation, phase/speed indicators, verified delivery counter and a dedicated results/limitations card.

All mission footage is **mission_02**, recorded on the frozen `experiments-final` tag at `993d4d345f67cdfec36c7ea147eedd452080e2bc`. Its 3/3 independently verified physical room arrivals illustrate one successful attempt; the original five-trial full-mission success rate remains **2/5 (40%)**, with failures 01, 03 and 04 retained. Supplementary mission_06 remains separate. Source chronology is preserved, acceleration is labelled and no other mission or unverified Gazebo footage is combined with this run. The custom robot is identified despite the legacy TurtleBot3 RViz display name.

The [clickable thumbnail in the main README](../../../README.md#demonstration-video) was extracted directly from the final MP4 at edited time 157.36 s. [Video/thumbnail provenance](demo/video-v2-provenance.json) records dimensions, duration and SHA-256 values. The local final export passed complete FFmpeg/OpenCV decoding and caption/counter/visual checks. The shared folder listing was inspected; the uploaded payload was not independently downloaded/rehashed.

The original unedited MKV and earlier `presentation-demo.mp4` remain unchanged in the local archive. The earlier edit was 211.96 s, 1280×800; its original probe/edit records remain under demo/ in this extract as historical v1 evidence. Agent label submissions used the equivalent production interface off-screen; no mouse gestures were recreated.

[raw_media_manifest.csv](raw_media_manifest.csv) records exact byte sizes and SHA-256 values for six MCAPs, six original videos, the retained v1 edit and the final v2 MP4. [Raw media checksums](checksums/raw-media-SHA256SUMS) resolve from the full archive evidence root. The complete [archive checksum manifest](checksums/archive-SHA256SUMS) covers 1,100 regular archive evidence files, including logs, actual labels and Fatima's package at the original collection finalisation; the later v2 video has its own entry in the updated raw-media checksums, and the retained environment build cache is excluded. Do not run that archive manifest from this smaller Git extract.

For the remaining TODO links, upload the corresponding complete asset, check recipient access and verify the downloaded checksum. Preserve failures and cohort labels. The lecturer needs repository access and, after upload, shared-recording access; a local filesystem path alone does not provide remote access.
