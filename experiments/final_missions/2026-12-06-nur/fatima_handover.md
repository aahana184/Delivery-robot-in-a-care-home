# Message ready for Fatima

Fatima, the five fresh frozen-tag S1 attempts are ready in `fatima_evaluation_bundle/`, mission_01 through mission_05. The source is `experiments-final`, commit `993d4d345f67cdfec36c7ea147eedd452080e2bc`; the custom robot used an 8 m sensor and loaded SLAM range, with occupancy threshold 0.10.

Missions 02 and 05 completed all three deliveries. Missions 01, 03 and 04 failed and remain included. Each directory has its readable MCAP, actual topic/type/count manifest, exact commands, source identity, startup registration, event/clock metadata and available lossless maps. Choose stages explicitly: only 02 and 05 have confirmed-handover maps; 03 and 04 also have exploration-end maps despite failed handover. All five have termination maps.

The main streams cover /map, /scan, /odom, /tf, /tf_static, /pose, /clock and /simulation/ground_truth, plus mission/navigation and delivery events. Use each run's actual manual-destinations.json and offline-alignment.json. Labels were agent-operated from observed live maps through the existing tool, with all production checks retained. Two raw /goal_pose frames are missing (03 Room 1 and 05 Room 3); their actual labels and submissions remain, and the final destination-file hashes match recorded mission events. See actual-label-validation.json.

The package README and evaluate_mapping.sh give exact external-path commands for your existing unchanged mapping tools. Every available map stage passed your loader; a single existing CLI smoke check also passed. Some historical executables hard-code their old dataset, offsets or fixture goals, so please use the provided same-run registration and actual targets when preparing localisation/arrival analysis. No evaluation script was changed.

Checksums are supplied per mission and at package level. Raw files are hard-linked to avoid duplicate storage locally but copy as ordinary complete files. Nothing has been uploaded to Google Drive. You retain the final mapping/localisation analysis.

# Delivery status

This message is prepared, not sent. Share the `fatima_evaluation_bundle` directory with its README and checksum files. Its contents are self-contained data; source/evaluation code is the separately identified frozen repository.

# Supplementary handover addendum — mission_06

One additional, separately labelled mission_06 is available under fatima_evaluation_bundle/mission_06/. It used the same frozen configuration and approved agent-operated labels, passed confirmed handover and three physical room arrivals, and remains excluded from the original 2/5 (40%) rate. The supplementary strict sampled point check passed 1/3.

Its readable bag, three canonical map stages, measured same-run registration, actual labels, all three raw label messages, source/protocol identity and checksums are included. Use the existing mapping commands with the mission_06 directory. No script was modified. This addendum is prepared, not sent; nothing has been uploaded.
