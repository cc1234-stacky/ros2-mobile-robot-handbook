# Vision evaluation data (TODO: capture on the real car)

This directory is intentionally empty of images for now. To produce real
accuracy numbers for `src/vision_cv_pipeline.py`:

1. Capture 60–100 frames with the car camera (320×240 JPEG is enough):
   strong light / shadow / dashed line / curve, ~15–25 frames each.
2. Label them in `labels.csv`:

   ```csv
   file,lane_offset,target
   frame_001.jpg,0.12,0
   frame_002.jpg,-0.35,1
   ```

   `lane_offset` = hand-labelled normalized lane offset [-1, 1],
   `target` = 1 when a red marker is present.
3. Run `python3 tools/vision_eval.py` — it reports offset MAE,
   red-marker precision/recall, ms/frame, and writes `eval_montage.png`
   (original | dark mask | Canny | overlay).

Until real frames land here, the only numbers available are from
`tools/vision_eval.py --synthetic`, which checks the harness on
generated images and must not be quoted as real-camera accuracy.
