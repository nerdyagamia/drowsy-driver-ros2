"""Train the open/closed eye classifier (HOG + RBF-SVM) from the Kaggle dataset.

Works with any dataset laid out as folders of eye crops whose names contain
"closed"/"close" or "open" (case-insensitive), e.g. the Kaggle
"dheerajperumandla/drowsiness-dataset" (train/Closed, train/Open) or the
MRL eye dataset split into Open/Closed folders.

  ros2 run drowsy_car train_eye_classifier --data ~/ros2_ws/datasets/drowsiness-dataset

Writes models/eye_state_svm.xml (in the source tree by default).
"""
import argparse
import glob
import os
import random

import cv2
import numpy as np

from drowsy_car.detector import EyeStateClassifier

EXT = ('.jpg', '.jpeg', '.png', '.bmp')


def label_for(dirname):
    n = os.path.basename(dirname).lower()
    if 'yawn' in n:
        return None
    if 'clos' in n:
        return 1
    if 'open' in n:
        return 0
    return None


def degrade(img, rng):
    """Make high-res dataset crops look like a webcam eye crop (~20-40 px)."""
    s = rng.randint(14, 40)
    small = cv2.resize(img, (s, s), interpolation=cv2.INTER_AREA)
    img = cv2.resize(small, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_LINEAR)
    a = rng.uniform(0.6, 1.4)
    b = rng.uniform(-30, 30)
    img = np.clip(img.astype(np.float32) * a + b, 0, 255).astype(np.uint8)
    if rng.random() < 0.5:
        img = cv2.flip(img, 1)
    return img


def random_crop(img, rng):
    h, w = img.shape[:2]
    sc = rng.uniform(0.85, 1.0)
    ch, cw = int(h * sc), int(w * sc)
    y = rng.randint(0, h - ch)
    x = rng.randint(0, w - cw)
    return img[y:y + ch, x:x + cw]


def main():
    default_out = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                               'models', 'eye_state_svm.xml')
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default=os.path.expanduser('~/ros2_ws/datasets/drowsiness-dataset'))
    ap.add_argument('--out', default=default_out)
    ap.add_argument('--augment', type=int, default=2, help='augmented copies per image')
    args = ap.parse_args()

    files = []
    for d in sorted(glob.glob(os.path.join(args.data, '**'), recursive=True)):
        if os.path.isdir(d):
            lab = label_for(d)
            if lab is None:
                continue
            for f in os.listdir(d):
                if f.lower().endswith(EXT):
                    files.append((os.path.join(d, f), lab))
    if not files:
        raise SystemExit(f'No Open/Closed folders found under {args.data}')
    print(f'{len(files)} images ({sum(l for _, l in files)} closed)')

    rng = random.Random(0)
    rng.shuffle(files)
    n_val = len(files) // 5
    splits = {'val': files[:n_val], 'train': files[n_val:]}
    hog = EyeStateClassifier.make_hog()

    def feats(items, augment):
        X, y = [], []
        for path, lab in items:
            img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
            if img is None:
                continue
            variants = [degrade(img, rng)]
            for _ in range(augment):
                variants.append(degrade(random_crop(img, rng), rng))
            for v in variants:
                X.append(hog.compute(EyeStateClassifier.preprocess(v)).ravel())
                y.append(lab)
        return np.array(X, np.float32), np.array(y, np.int32)

    Xtr, ytr = feats(splits['train'], args.augment)
    Xva, yva = feats(splits['val'], 0)
    print(f'train {Xtr.shape}, val {Xva.shape}')

    svm = cv2.ml.SVM_create()
    svm.setType(cv2.ml.SVM_C_SVC)
    svm.setKernel(cv2.ml.SVM_RBF)
    svm.setC(4.0)
    svm.setGamma(0.5)
    svm.setTermCriteria((cv2.TERM_CRITERIA_MAX_ITER + cv2.TERM_CRITERIA_EPS, 2000, 1e-4))
    svm.train(Xtr, cv2.ml.ROW_SAMPLE, ytr)

    _, pred = svm.predict(Xva)
    acc = float((pred.ravel().astype(np.int32) == yva).mean())
    _, raw = svm.predict(Xva, flags=cv2.ml.STAT_MODEL_RAW_OUTPUT)
    sign_ok = float(((-raw.ravel() > 0).astype(np.int32) == yva).mean())
    print(f'validation accuracy: {acc * 100:.1f}%  (raw-sign agreement {sign_ok * 100:.1f}%)')
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    svm.save(args.out)
    print(f'saved {args.out}')


if __name__ == '__main__':
    main()
