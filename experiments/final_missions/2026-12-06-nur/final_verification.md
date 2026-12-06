# Final verification

All five official attempts are accounted for: 02 and 05 passed; 01, 03 and 04 failed and are retained. All used experiments-final / 993d4d345f67cdfec36c7ea147eedd452080e2bc with the custom robot and frozen configuration.

- Frozen source: 395 tracked blobs matched the tag; clean status passed again after archival.
- Original checkout: HEAD, dirty status, tracked diff, dirty-file content hashes and stash all unchanged. Referenced historical provenance artifacts retain their checksums.
- Five bags: closed and fully readable; required topics and startup registration present. All 128 adapter results match action UUID/status evidence; observed per-source DecisionEvent sequences are contiguous.
- Labels: all 12 accepted labels have actual destination files matching hashes in recorded mission events. Two raw /goal_pose frames are absent and disclosed (03 Room 1, 05 Room 3); no frames were reconstructed. Production acceptance is preserved separately from helper acknowledgements.
- Maps: 11 canonical stages passed Fatima's unchanged loader; source event cutoffs are verified. One unchanged mapping CLI smoke check passed. Actual labels and measured same-run registration accompany the bags.
- Video: five originals and the 211.96 s edited H.264/yuv420p MP4 fully decoded. Visual caption review passed; only mission_02 footage is used and the failed-trial context is explicit.
- Process cleanup: all runs stopped safely before finalisation; the experiment container is now stopped and this task's sleep assertion released.
- Integrity: per-mission Fatima checksum sets and package checksum manifest verified. Root SHA256SUMS covers the regular evidence files; environment build cache is retained but excluded as documented.

No source/configuration/model/launch/test/navigation-parameter change, commit, push or merge was performed. No upload or external message occurred. Fatima's final mapping/localisation analysis and any future investigation of the preserved failures remain separate work, not missing raw-data deliverables.
