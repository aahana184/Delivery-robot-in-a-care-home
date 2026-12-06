# Raw recordings and demonstration video

The complete local archive is preserved at:

```text
/Users/nurmuhdnazmi/Documents/uni/carehome-final-experiments-2026-12-06-993d4d3/evidence
```

This path is on Nur's collection machine. The repository contains compact evidence extracts; access to the external files is required for bag replay, full independent event reanalysis and video viewing. Fatima's evaluation bundle is now available through the shared folder below. Original screen recordings and demonstration-video sharing remain unverified; their placeholders are retained.

| Asset | Path relative to the archive evidence root | Shared Drive link |
|---|---|---|
| Complete collection archive, including screen videos | `mission_01/` through `mission_06/` | TODO: upload and add shared folder URL |
| Six ROS recordings | `fatima_evaluation_bundle/mission_0N/bag/` inside the shared folder | [Shared evaluation bundle](https://drive.google.com/drive/folders/1uDUEXb_gT-157SY0VXne5-4Dr-lOzC_j?usp=sharing) |
| Six unedited screen recordings | `mission_0N/screen-original.mkv` | TODO: add original-videos folder URL |
| Presentation MP4 | `demo/presentation-demo.mp4` | TODO: add presentation-video URL |
| First successful unedited full demonstration | `mission_02/screen-original.mkv` | TODO: add original-demo URL |
| Fatima's self-contained evaluation inputs | `fatima_evaluation_bundle/` | [Shared evaluation bundle](https://drive.google.com/drive/folders/1uDUEXb_gT-157SY0VXne5-4Dr-lOzC_j?usp=sharing) |

## Shared evaluation bundle contents

Open [the shared Missions folder](https://drive.google.com/drive/folders/1uDUEXb_gT-157SY0VXne5-4Dr-lOzC_j?usp=sharing), then enter `fatima_evaluation_bundle/`. Public folder listings were checked on 6 December 2026 and show:

- `mission_01/`–`mission_05/`: the five official attempts, including all three failures; the official success rate remains 2/5 (40%).
- `mission_06/`: the separately reported successful supplementary attempt, excluded from the original denominator.
- Each mission's `bag/bag_0.mcap` and `bag/metadata.yaml`, topic inventory, process/recording manifest, mission/delivery event records, audit, same-run `offline-alignment.json`, runtime evidence and result/action cross-checks.
- Fourteen available canonical occupancy-map stages in JSON/PGM/YAML. Actual accepted destination labels and label-selection/history records are present for missions 02–06; mission_01 received no labels.
- Package/per-mission `SHA256SUMS`, `README.md`, `evaluate_mapping.sh`, `frozen_commit.txt`, evaluation-only room bounds, and the `frozen_inputs/` and `provenance/` folders.

This check established visible folder/file availability; the uploaded payloads were not downloaded or independently rehashed. After downloading `fatima_evaluation_bundle/`, verify its own `SHA256SUMS` from that directory. It is an evaluation package, not the complete collection archive described above. **No demonstration video or original screen recording was verified in this folder.** The separate video links remain pending/unverified.

`demo/mission_02-original.mkv` is a local hardlink to `mission_02/screen-original.mkv`; its bytes are identical and it need not be uploaded twice. Raw bags and canonical maps are also hard-linked into Fatima's bundle locally. A normal copy/upload produces complete files.

The presentation MP4 is 211.96 s (3 min 31.96 s), H.264/yuv420p, 1280×800, 25 fps. It uses only genuine mission_02 footage in recorded order, with 3.5× exploration and 2× delivery explicitly captioned. It includes the original five-trial 2/5 context; it does not combine missions. Agent label submissions were performed through the equivalent production interface off-screen; no mouse gestures were recreated. Every original video and the edited MP4 passed full decoding during collection; probe/edit records are under demo/ in this extract.

[raw_media_manifest.csv](raw_media_manifest.csv) records exact byte sizes and SHA-256 values for six MCAPs, six original videos and the edited MP4. [Raw media checksums](checksums/raw-media-SHA256SUMS) resolve from the full archive evidence root. The complete [archive checksum manifest](checksums/archive-SHA256SUMS) covers 1,100 regular archive evidence files, including logs, actual labels and Fatima's package; the retained environment build cache is excluded. Do not run that archive manifest from this smaller Git extract.

For the remaining TODO links, upload the corresponding complete asset, check recipient access and verify the downloaded checksum. Preserve failures and cohort labels. The lecturer needs repository access and, after upload, shared-recording access; a local filesystem path alone does not provide remote access.
