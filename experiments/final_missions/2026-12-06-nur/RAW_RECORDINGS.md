# Raw recordings and demonstration video

The complete local archive is preserved at:

```text
/Users/nurmuhdnazmi/Documents/uni/carehome-final-experiments-2026-12-06-993d4d3/evidence
```

This path is on Nur's collection machine. The repository contains compact evidence extracts; access to the external files is required for bag replay, full independent event reanalysis and video viewing. Shared Drive links are pending and have not been verified or uploaded by this task.

| Asset | Path relative to the archive evidence root | Shared Drive link |
|---|---|---|
| All original recordings and logs | `mission_01/` through `mission_06/` | TODO: upload and add shared folder URL |
| Six ROS recordings | `mission_0N/bag/` (MCAP and metadata) | TODO: add raw-recordings folder URL |
| Six unedited screen recordings | `mission_0N/screen-original.mkv` | TODO: add original-videos folder URL |
| Presentation MP4 | `demo/presentation-demo.mp4` | TODO: add presentation-video URL |
| First successful unedited full demonstration | `mission_02/screen-original.mkv` | TODO: add original-demo URL |
| Fatima's self-contained evaluation inputs | `fatima_evaluation_bundle/` | TODO: add evaluation-package folder URL |

`demo/mission_02-original.mkv` is a local hardlink to `mission_02/screen-original.mkv`; its bytes are identical and it need not be uploaded twice. Raw bags and canonical maps are also hard-linked into Fatima's bundle locally. A normal copy/upload produces complete files.

The presentation MP4 is 211.96 s (3 min 31.96 s), H.264/yuv420p, 1280×800, 25 fps. It uses only genuine mission_02 footage in recorded order, with 3.5× exploration and 2× delivery explicitly captioned. It includes the original five-trial 2/5 context; it does not combine missions. Agent label submissions were performed through the equivalent production interface off-screen; no mouse gestures were recreated. Every original video and the edited MP4 passed full decoding during collection; probe/edit records are under demo/ in this extract.

[raw_media_manifest.csv](raw_media_manifest.csv) records exact byte sizes and SHA-256 values for six MCAPs, six original videos and the edited MP4. [Raw media checksums](checksums/raw-media-SHA256SUMS) resolve from the full archive evidence root. The complete [archive checksum manifest](checksums/archive-SHA256SUMS) covers 1,100 regular archive evidence files, including logs, actual labels and Fatima's package; the retained environment build cache is excluded. Do not run that archive manifest from this smaller Git extract.

Before replacing any TODO link, upload the corresponding complete asset, check recipient access and verify the downloaded checksum. Preserve failures and cohort labels. The lecturer needs repository access and, after upload, shared-recording access; a local filesystem path alone does not provide remote access.
