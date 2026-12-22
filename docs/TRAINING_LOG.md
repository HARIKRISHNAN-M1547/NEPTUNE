# Crack detector - training log

Keep one entry per training run. Compare runs by the **image-level** table and by tests
on your own photos, not only by mAP.

## Run `v9s_baseline` (30 Nov 2026)

| Item | Value |
|---|---|
| Model | YOLOv9s (`yolov9s.pt`, Ultralytics), one class `crack` |
| Data | DamSegment *Damage Detection* (crack class only; spalling dropped) + crack-free images from DamSegment *Damage Classification / Non-Crack* + underwater-style copies of half the training images |
| Size | train 1,948 images (1,313 original + about 635 underwater-style copies), val 375, test 187 (145 cracked, 42 crack-free) |
| Split | by scene, no leakage (`tools/prepare_dataset.py`) |
| Training | Google Colab T4, imgsz 640, batch 16, up to 100 epochs, patience 20 |
| Result of training | stopped early after 94 epochs; best epoch 71; validation loss flat from about epoch 50 (more epochs will not help) |

### Box-level metrics (validation set, last epochs)

| precision | recall | mAP50 | mAP50-95 |
|---|---|---|---|
| about 0.49-0.52 | about 0.47-0.50 | about 0.44-0.45 | about 0.22 |

These are modest because the dataset labels are inconsistent: easy images have one box
around a whole crack, hard images split a crack into many small or loose boxes. Box
matching is strict, so the model is penalised even when it finds the crack.

### Image-level check (test set, 187 images) - the practical result

For every test image that really contains a crack: did the model draw at least one box?
For every crack-free image: did it raise a false alarm?

| conf | cracked images where a crack was found | false alarms on crack-free images |
|---|---|---|
| 0.05 | 145/145 = 100 % | 7/42 = 17 % |
| 0.10 | 144/145 = 99 % | 2/42 = 5 % |
| 0.15 | 144/145 = 99 % | 1/42 = 2 % |
| 0.25 | 141/145 = 97 % | 0/42 = 0 % |
| 0.35 | 136/145 = 94 % | 0/42 = 0 % |
| 0.50 | 115/145 = 79 % | 0/42 = 0 % |

Working threshold for now: **0.25** (0.15 if confirmed over several video frames).

### Caveats - read before trusting these numbers
- The crack-free test images come from a different folder than the cracked ones. If they
  differ in size or style, part of the score may come from recognising the source rather
  than the crack. Check image sizes and, above all, test on photos the model has never
  seen (own walls, joints, stains, formwork lines).
- 42 crack-free images is a small sample: 0 false alarms only shows the true rate is
  probably below about 7 %.
- All training data is above water. Own underwater tank photos are still needed, kept as a
  test-only set.
- Boxes around winding cracks are larger than the crack, so a crack length taken from a
  box is only a rough upper estimate.

### Ideas, in order of expected value
1. Test on own wall photos and tank photos (`tools/test_model.py`); add the failure cases to
   the training data with correct labels.
2. Require a detection in 2 of the last 5 video frames, and use a lower threshold.
3. Raise the image size (imgsz 800-960) for thin cracks; check the speed cost on the Pi.
4. Make labels consistent (or use the dataset's segmentation masks and train a
   segmentation model, which also gives better crack lengths).
5. Compare `yolov9t`, and newer small Ultralytics models, by recall on own photos and by
   frames per second measured on the Raspberry Pi 5.

### Files
- Weights: `best.pt` is on Google Drive (`neptune/runs/v9s_baseline/weights/`) and in
  `models/` locally. It is git-ignored; publish it as a GitHub Release if needed.
- Training curves: `results.png` in the same Drive run folder (optionally copy it to
  `docs/training_results_v9s_baseline.png`).
- Notebook: `training/train_crack_detector.ipynb`.
