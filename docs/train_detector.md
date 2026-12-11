# Collect, label, evaluate and fine-tune the litter detector

The agent cannot run training here and has no results. Every number for the
real model is "TODO: Bryan, from real runs".

## 1. Collect frames on the Pi

Stop the detector (the camera stream takes one client), then per scene:

    ros2 run trash_vision capture_dataset --surface grass --lighting sun --litter can --distance 0.4

Enter saves a frame, `litter=bottle distance=0.6` changes the metadata,
`note=half buried` adds a note, `q` quits. `--interval 2` also saves a frame
every 2 s. Frames go to `~/curiosity_dataset/<session>/images/*.jpg`, with one
JSON per frame in `meta/` (surface, lighting, litter_type, distance_m, note).
Nothing is uploaded; `detector.mapping_enabled` is not used. Include empty
scenes (no litter) and the robot's own hoop/arm in view: they teach the model
what NOT to detect. Copy off the Pi with
`rsync -a <pi>:~/curiosity_dataset/ ./curiosity_dataset/`.

## 2. Label (YOLO format)

Use any labeller that exports YOLO detection txt (for example Label Studio
or CVAT, both free and local). One `<image name>.txt` per image in a
`labels/` folder next to `images/`, one line per object `cls cx cy w h`
(normalized 0..1). An image with no litter gets an empty or no txt file.

The class ids MUST match the current model's. Print them on the Pi with

    python3 -c "from ultralytics import YOLO; print(YOLO('<model_path>', task='detect').names)"

and write them in `data.yaml` (same order). Split by session (not by frame,
neighbouring frames are near-copies) into `train/`, `val/` and `test/`:

    dataset/
      data.yaml        # path: <abs path to dataset>, train: train/images, val: val/images, test: test/images, names: {0: ..., 1: ...}
      train/images  train/labels
      val/images    val/labels
      test/images   test/labels

## 3. Score the current model (Pi or laptop)

    ros2 run trash_vision eval_detector --model <model_path> --images dataset/test/images --names dataset/data.yaml

Without ROS: `python3 -m trash_vision.eval_detector ...` from
`src/trash_vision`. It prints precision, recall, F1 per class and a confusion
table (rows true, columns predicted, `background` = missed or false box) at
`detector.confidence`, then the F1 per threshold 0.05..0.95 and the best one.
Paste `detector.confidence: <best>` into `robot.yaml` if you agree with it.
`--predictions <dir>` scores saved `yolo predict save_txt=True save_conf=True`
outputs instead of running a model.

## 4. Fine-tune on a GPU machine

On a machine with an NVIDIA GPU (or a free Colab/Kaggle GPU):

    python3 -m venv yolo && . yolo/bin/activate
    pip install ultralytics
    # start from the current weights if you have the .pt, else yolov8n.pt
    yolo detect train data=dataset/data.yaml model=<current>.pt epochs=100 imgsz=640 batch=16 patience=20 project=runs name=curiosity
    yolo detect val data=dataset/data.yaml model=runs/curiosity/weights/best.pt split=test
    yolo export model=runs/curiosity/weights/best.pt format=ncnn imgsz=640

Copy `runs/curiosity/weights/best_ncnn_model/` to the Pi, run step 3 on the
same test folder with the old and the new model, and only switch
`detector.model_path` if the new one is better on the test set. Write both
results in `docs/TEST_LOG.md`.

Notes: keep `imgsz` the same as the Pi uses. A `.pt` file of the current
model is needed to fine-tune from it; the NCNN folder alone cannot be
trained. Results: TODO: Bryan, from real runs.
