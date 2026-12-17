#!/usr/bin/env python3
"""Trainiert das Spur-Modell (Kamerabild -> offset, curve) und exportiert es als ONNX.

Das Modell lernt dieselben Grössen wie der RowLaneDetector auf dem Pi:
  offset  -1..1  Spurmitte relativ zur Bildmitte (+ = rechts)
  curve    0..1  Krümmung voraus (0 = gerade, 1 = scharfe Kurve)
Damit ersetzt es später nur den Detektor; Regler, Kurvenbremse und Lidar-Stopp bleiben.

Daten: Ordner mit Fahrtaufzeichnungen vom Pi (logs/drive_*/drive.csv + img/*.jpg).
Optional: data/corrections.csv (Spalten drive,image,offset,curve) überschreibt/ergänzt Labels,
z. B. von Hand korrigierte Stellen, an denen der Detektor falsch lag oder die Linie verlor.

Beispiele (MacBook, im venv):
  python train.py --data ~/roboracer-ml/data                     # MobileNetV3-Small, vortrainiert
  python train.py --data ~/roboracer-ml/data --arch small        # kleines eigenes CNN zum Vergleich
  python train.py --data ~/roboracer-ml/data --val-drives drive_20261203_142059 --epochs 40

Handfahrten lernen (--target hand, seit 2026-12-05, MacBook): nur Fahrten mit manual=1
(MANUAL=1 ./start_auto.sh, Handy-Steuerung). Das Modell lernt dann statt der Detektor-Werte:
  Ausgang 0 = deine Lenkung -1..1 (Mittel über die nächsten --steer-lead s: gleicht die Reaktionszeit aus)
  Ausgang 1 = Kurve voraus 0..1 (grösste |Lenkung| in den nächsten --curve-ahead s, für die Kurvenbremse)
Ältere Fahrten ohne Spalte manual werden dabei automatisch weggelassen.
  python train.py --data ~/roboracer-ml/data --target hand

Wächter als Lehrer (--target mix, seit 2026-12-05): Handfahrten wie bei hand, dazu autonome Fahrten
mit Spalte guard. Label = gefahrene Lenkung (Modell + Korrektur des Spurhalte-Wächters). Bilder, in
denen der Wächter korrigiert hat, zählen --guard-weight-fach (dort steht eine bessere Lenkung als die
des Modells). Weggelassen: Bilder ausserhalb der Spur (Wächter lenkt allein: steer == guard) und die
--pre-out s davor (Modell lenkte schon falsch), sowie Rennabschnitte, in denen der Wächter aus war.
Normale autonome Bilder nur jedes --auto-every-te (Nachbarbilder sind fast gleich).
  python train.py --data ~/roboracer-ml/data --target mix
Ausgabe: runs/<zeit>/model.onnx, model.json (Kenndaten), best.pt, val_plot.png, log.txt
"""
import argparse
import csv
import glob
import json
import os
import random
import time

import cv2
import numpy as np
import torch
import torch.nn as nn

import ml_preprocess as mp


# ----------------------------------------------------------------------------- Daten
def load_samples(data_dir, only_enabled=False):
    """Liest alle drive_*/drive.csv. Rückgabe: Liste von dicts (drive, path, offset, curve)."""
    fixes = {}
    fix_path = os.path.join(data_dir, 'corrections.csv')
    if os.path.exists(fix_path):
        with open(fix_path, newline='') as f:
            for r in csv.DictReader(f):
                fixes[(r['drive'], r['image'])] = (float(r['offset']), float(r['curve']))
        print(f'Korrekturen geladen: {len(fixes)} ({fix_path})')

    samples, skipped = [], 0
    for csv_path in sorted(glob.glob(os.path.join(data_dir, 'drive_*', 'drive.csv'))):
        drive = os.path.basename(os.path.dirname(csv_path))
        with open(csv_path, newline='') as f:
            for r in csv.DictReader(f):
                img = r.get('image', '')
                if not img:
                    continue                         # nur jedes n-te Bild wurde gespeichert
                if only_enabled and r.get('enabled') != '1':
                    continue                         # Standbilder (Fahrt gesperrt) weglassen
                key = (drive, img)
                if key in fixes:
                    off, cur = fixes[key]
                elif r.get('offset', '') == '':
                    skipped += 1                     # Detektor ohne Ergebnis -> kein Label
                    continue
                else:
                    off, cur = float(r['offset']), float(r.get('curve') or 0.0)
                path = os.path.join(os.path.dirname(csv_path), 'img', img)
                if os.path.exists(path):
                    samples.append({'drive': drive, 'path': path,
                                    'offset': float(np.clip(off, -1, 1)),
                                    'curve': float(np.clip(cur, 0, 1))})
    print(f'{len(samples)} Bilder mit Label, {skipped} ohne Label übersprungen '
          f'(-> Kandidaten für corrections.csv)')
    return samples


def load_hand_samples(data_dir, steer_lead=0.15, curve_ahead=0.6):
    """Handfahrten (manual=1): Label = Lenkung (leicht vorausgemittelt) und Kurve voraus.

    Rückgabe wie load_samples: dicts mit drive, path, offset (= Lenkung), curve (= Kurve voraus).
    Nur Bilder, bei denen das Auto fuhr (Gas > 0); Stand und Pausen zeigen nichts übers Lenken.
    """
    samples, drives = [], []
    for csv_path in sorted(glob.glob(os.path.join(data_dir, 'drive_*', 'drive.csv'))):
        drive = os.path.basename(os.path.dirname(csv_path))
        with open(csv_path, newline='') as f:
            rows = list(csv.DictReader(f))
        if not rows or rows[0].get('manual') != '1':
            continue                                 # keine Handfahrt
        t = np.array([float(r['t']) for r in rows])
        steer = np.array([float(r['steer'] or 0) for r in rows])
        n0 = len(samples)
        for i, r in enumerate(rows):
            if not r.get('image') or r.get('enabled') != '1' or float(r.get('thr') or 0) <= 0:
                continue
            j = np.searchsorted(t, t[i] + steer_lead, side='right')
            k = np.searchsorted(t, t[i] + curve_ahead, side='right')
            path = os.path.join(os.path.dirname(csv_path), 'img', r['image'])
            if os.path.exists(path):
                samples.append({'drive': drive, 'path': path,
                                'offset': float(np.clip(steer[i:max(j, i + 1)].mean(), -1, 1)),
                                'curve': float(np.clip(np.abs(steer[i:max(k, i + 1)]).max(), 0, 1))})
        drives.append(f'{drive} ({len(samples) - n0})')
    print(f'Handfahrten: {", ".join(drives) or "keine"} -> {len(samples)} Bilder')
    return samples


def load_guard_samples(data_dir, steer_lead=0.15, curve_ahead=0.6, pre_out=1.5, guard_weight=3,
                       auto_every=2):
    """Autonome Fahrten mit Wächter: Label = gefahrene Lenkung, Wächter-Stellen mehrfach."""
    samples, info = [], []
    for csv_path in sorted(glob.glob(os.path.join(data_dir, 'drive_*', 'drive.csv'))):
        drive = os.path.basename(os.path.dirname(csv_path))
        with open(csv_path, newline='') as f:
            rows = list(csv.DictReader(f))
        if not rows or 'guard' not in rows[0] or rows[0].get('manual') != '0':
            continue
        t = np.array([float(r['t']) for r in rows])
        steer = np.array([float(r['steer'] or 0) for r in rows])
        guard = np.array([float(r['guard'] or 0) for r in rows])
        race = np.array([r.get('track_pos', '') != '' for r in rows])
        outside = (guard != 0) & (np.abs(steer - guard) < 1e-3)
        skip = outside.copy()
        for i in np.flatnonzero(outside[1:] & ~outside[:-1]) + 1:   # Beginn jeder Episode ausserhalb
            skip |= (t >= t[i] - pre_out) & (t < t[i])
        if race.any() and not (guard[race] != 0).any() and (guard[~race] != 0).any():
            skip |= race                                            # Rennen lief ohne Wächter
        n_g = n_a = 0
        for i, r in enumerate(rows):
            if skip[i] or not r.get('image') or r.get('enabled') != '1' or float(r.get('thr') or 0) <= 0:
                continue
            g = guard[i] != 0
            if not g and i % auto_every:
                continue
            path = os.path.join(os.path.dirname(csv_path), 'img', r['image'])
            if not os.path.exists(path):
                continue
            j = np.searchsorted(t, t[i] + steer_lead, side='right')
            k = np.searchsorted(t, t[i] + curve_ahead, side='right')
            sm = {'drive': drive, 'path': path,
                  'offset': float(np.clip(steer[i:max(j, i + 1)].mean(), -1, 1)),
                  'curve': float(np.clip(np.abs(steer[i:max(k, i + 1)]).max(), 0, 1)),
                  'weight': guard_weight if g else 1}
            samples.append(sm)
            n_g += g
            n_a += not g
        info.append(f'{drive} ({n_g} Wächter, {n_a} normal, {int(skip.sum())} weggelassen)')
    print('Autonome Fahrten: ' + ('; '.join(info) or 'keine'))
    return samples


def augment(crop, offset, rng):
    """Zufällige Veränderungen nur fürs Training. Gibt (crop, offset) zurück."""
    if rng.random() < 0.5:                           # spiegeln: offset dreht, curve bleibt
        crop = crop[:, ::-1]
        offset = -offset
    img = crop.astype(np.float32)
    img = img * rng.uniform(0.7, 1.3) + rng.uniform(-25, 25)        # Kontrast / Helligkeit
    if rng.random() < 0.5:                           # leichter Farbstich (Licht, Weissabgleich)
        img = img * rng.uniform(0.9, 1.1, size=3)
    if rng.random() < 0.3:                           # künstlicher Lichtfleck (Spiegelung)
        h, w = img.shape[:2]
        cx, cy = rng.uniform(0, w), rng.uniform(0, h)
        sx, sy = rng.uniform(5, 30), rng.uniform(3, 12)
        yy, xx = np.mgrid[0:h, 0:w]
        blob = np.exp(-(((xx - cx) / sx) ** 2 + ((yy - cy) / sy) ** 2))
        img = img + blob[..., None] * rng.uniform(60, 160)
    if rng.random() < 0.3:                           # Rauschen
        img = img + rng.normal(0, 6, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8), offset


class DriveDataset(torch.utils.data.Dataset):
    def __init__(self, samples, train):
        self.samples = samples
        self.train = train
        self.rng = np.random.default_rng()
        self.cache = {}

    def __len__(self):
        return len(self.samples)

    def __getitem__(self, i):
        s = self.samples[i]
        crop = self.cache.get(i)
        if crop is None:
            crop = mp.crop_bgr(cv2.imread(s['path']))
            self.cache[i] = crop
        off = s['offset']
        if self.train:
            crop, off = augment(crop, off, self.rng)
        x = torch.from_numpy(mp.to_tensor_array(crop))
        y = torch.tensor([off, s['curve']], dtype=torch.float32)
        return x, y


# ----------------------------------------------------------------------------- Modelle
class LaneNet(nn.Module):
    """Gemeinsamer Kopf: Ausgang offset (tanh, -1..1) und curve (sigmoid, 0..1)."""

    def __init__(self, arch='mobilenet', pretrained=True):
        super().__init__()
        if arch == 'mobilenet':
            import torchvision
            w = torchvision.models.MobileNet_V3_Small_Weights.IMAGENET1K_V1 if pretrained else None
            net = torchvision.models.mobilenet_v3_small(weights=w)
            self.features = net.features
            feat = 576
        else:                                        # kleines eigenes CNN (PilotNet-ähnlich)
            def block(i, o, s):
                return nn.Sequential(nn.Conv2d(i, o, 3, s, 1), nn.BatchNorm2d(o), nn.ReLU(inplace=True))
            self.features = nn.Sequential(block(3, 24, 2), block(24, 32, 2), block(32, 48, 2),
                                          block(48, 64, 2), block(64, 96, 1))
            feat = 96
        self.pool = nn.AdaptiveAvgPool2d(1)
        self.head = nn.Sequential(nn.Flatten(), nn.Linear(feat, 128), nn.ReLU(inplace=True),
                                  nn.Dropout(0.2), nn.Linear(128, 2))

    def forward(self, x):
        z = self.head(self.pool(self.features(x)))
        return torch.stack([torch.tanh(z[:, 0]), torch.sigmoid(z[:, 1])], dim=1)


# ----------------------------------------------------------------------------- Training
def pick_device(name):
    if name != 'auto':
        return torch.device(name)
    if torch.backends.mps.is_available():
        return torch.device('mps')                   # MacBook (Apple-GPU)
    if torch.cuda.is_available():
        return torch.device('cuda')
    return torch.device('cpu')


def evaluate(model, loader, device):
    model.eval()
    preds, labels = [], []
    with torch.no_grad():
        for x, y in loader:
            preds.append(model(x.to(device)).cpu())
            labels.append(y)
    p, y = torch.cat(preds).numpy(), torch.cat(labels).numpy()
    return p, y, np.abs(p - y).mean(axis=0)


def split_tail_all(samples, frac=0.2):
    """Von JEDER Fahrt die letzten frac (zeitlich) zur Validierung: misst, wie gut das Modell alle
    Strecken kann (seit 2026-12-17, --val-tail-all)."""
    tr, va = [], []
    for d in sorted({s['drive'] for s in samples}):
        nd = [s for s in samples if s['drive'] == d]
        k = max(1, int(len(nd) * frac))
        tr += nd[:-k]
        va += nd[-k:]
    print(f'Validierung: letzte {frac*100:.0f} % jeder Fahrt ({len({s["drive"] for s in va})} Fahrten)')
    return tr, va


def split(samples, val_drives, seed):
    drives = sorted({s['drive'] for s in samples})
    if val_drives:
        val = set(val_drives)
    elif len(drives) >= 2:
        # Jüngste Fahrt: nur die letzten 20 % (zeitlich) zur Validierung, der Rest ins Training.
        # Früher ganz zur Validierung -> auf einer neuen Strecke lernte das Modell die neue Strecke nie
        # (2026-12-11 13:49: nur alte Strecke trainiert).
        newest = drives[-1]
        nd = [s for s in samples if s['drive'] == newest]
        k = max(1, len(nd) // 5)
        va = nd[-k:]
        tr = [s for s in samples if s['drive'] != newest] + nd[:-k]
        print(f'Training: {sorted({s["drive"] for s in tr})} (von {newest} die ersten 80 %)\n'
              f'Validierung: letzte 20 % von {newest}')
        return tr, va
    else:
        # Nachbarbilder sind fast gleich: zufällig gemischt wären die Val-Werte viel zu gut.
        # Darum die letzten 20 % der Fahrt (zeitlich) als Validierung.
        print('Nur eine Fahrt -> Validierung = letzte 20 % der Fahrt.')
        k = max(1, len(samples) // 5)
        return samples[:-k], samples[-k:]
    tr = [s for s in samples if s['drive'] not in val]
    va = [s for s in samples if s['drive'] in val]
    print(f'Training: {sorted({s["drive"] for s in tr})}\nValidierung: {sorted(val)}')
    return tr, va


def export_onnx(model, path):
    """Export auf CPU, Batch 1, und Vergleich ONNX Runtime <-> PyTorch."""
    model = model.cpu().eval()
    dummy = torch.randn(1, 3, mp.INPUT_H, mp.INPUT_W)
    kw = dict(input_names=['image'], output_names=['pred'], opset_version=17)
    try:
        torch.onnx.export(model, dummy, path, dynamo=False, **kw)
    except TypeError:                                # ältere torch-Versionen ohne dynamo-Argument
        torch.onnx.export(model, dummy, path, **kw)
    import onnxruntime as ort
    sess = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
    with torch.no_grad():
        ref = model(dummy).numpy()
    out = sess.run(None, {'image': dummy.numpy()})[0]
    diff = float(np.abs(out - ref).max())
    t0 = time.perf_counter()
    for _ in range(50):
        sess.run(None, {'image': dummy.numpy()})
    ms = (time.perf_counter() - t0) / 50 * 1000
    return diff, ms


def save_plot(p, y, samples, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    for k, name in enumerate(['offset', 'curve']):
        ax[k].plot(y[:, k], label='Label (Detektor/Korrektur)', lw=1)
        ax[k].plot(p[:, k], label='Modell', lw=1)
        ax[k].set_ylabel(name)
        ax[k].grid(alpha=0.3)
    ax[0].legend(loc='upper right')
    ax[1].set_xlabel('Bild in der Validierungsfahrt ' + ', '.join(sorted({s['drive'] for s in samples})))
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data', required=True, help='Ordner mit drive_*/ (vom Pi kopiert)')
    ap.add_argument('--arch', choices=['mobilenet', 'small'], default='mobilenet')
    ap.add_argument('--no-pretrained', action='store_true', help='MobileNet ohne ImageNet-Gewichte')
    ap.add_argument('--epochs', type=int, default=30)
    ap.add_argument('--batch', type=int, default=32)
    ap.add_argument('--lr', type=float, default=1e-3)
    ap.add_argument('--val-tail-all', action='store_true',
                    help='von jeder Fahrt die letzten 20 %% validieren (Mehr-Strecken-Modell)')
    ap.add_argument('--wide', action='store_true',
                    help='volles 16:9-Bild (preprocess_version 2) statt 4:3-Mitte')
    ap.add_argument('--init-from', default=None,
                    help='Fine-Tuning: mit den Gewichten dieses Laufs starten (runs/<zeit>/best.pt oder Ordner)')
    ap.add_argument('--curve-weight', type=float, default=0.5, help='Gewicht von curve im Loss')
    ap.add_argument('--only-enabled', action='store_true',
                    help='nur Bilder mit freigegebener Fahrt (ohne Standbilder vor dem Start)')
    ap.add_argument('--val-drives', nargs='*', help='Fahrten nur für die Validierung')
    ap.add_argument('--target', choices=['detector', 'hand', 'mix'], default='detector',
                    help='detector = offset/curve vom Detektor, hand = Lenkung aus Handfahrten, '
                         'mix = Handfahrten + autonome Fahrten mit Wächter-Korrekturen')
    ap.add_argument('--guard-weight', type=int, default=3, help='mix: Wächter-Bilder so oft im Training')
    ap.add_argument('--pre-out', type=float, default=1.5, help='mix: so viele s vor dem Abkommen weglassen')
    ap.add_argument('--auto-every', type=int, default=2, help='mix: normale autonome Bilder nur jedes n-te')
    ap.add_argument('--steer-lead', type=float, default=0.15, help='hand: Lenkung über so viele s voraus mitteln')
    ap.add_argument('--curve-ahead', type=float, default=0.6, help='hand: Kurve voraus über so viele s')
    ap.add_argument('--device', default='auto', help='auto | mps | cuda | cpu')
    ap.add_argument('--out', default='runs')
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    if a.wide:
        mp.set_version(2)                        # volles 16:9 (muss vor allem anderen passieren)

    torch.manual_seed(a.seed)
    random.seed(a.seed)
    if a.target == 'hand':
        samples = load_hand_samples(os.path.expanduser(a.data), a.steer_lead, a.curve_ahead)
    elif a.target == 'mix':
        samples = (load_hand_samples(os.path.expanduser(a.data), a.steer_lead, a.curve_ahead)
                   + load_guard_samples(os.path.expanduser(a.data), a.steer_lead, a.curve_ahead,
                                        a.pre_out, a.guard_weight, a.auto_every))
    else:
        samples = load_samples(os.path.expanduser(a.data), a.only_enabled)
    if len(samples) < 20:
        raise SystemExit('Zu wenige Bilder. Fahrten mit record_image_every=1 aufnehmen.')
    tr, va = split_tail_all(samples) if a.val_tail_all else split(samples, a.val_drives, a.seed)
    if any(s.get('weight', 1) > 1 for s in tr):          # Wächter-Bilder mehrfach ins Training
        tr = [s for s in tr for _ in range(int(s.get('weight', 1)))]
    device = pick_device(a.device)
    run = os.path.join(a.out, time.strftime('%Y%m%d_%H%M%S'))
    os.makedirs(run, exist_ok=True)
    log = open(os.path.join(run, 'log.txt'), 'w')

    def say(msg):
        print(msg)
        log.write(msg + '\n')
        log.flush()

    say(f'Gerät: {device} | Architektur: {a.arch} | Train {len(tr)} / Val {len(va)} Bilder')
    dl_tr = torch.utils.data.DataLoader(DriveDataset(tr, True), batch_size=a.batch, shuffle=True)
    dl_va = torch.utils.data.DataLoader(DriveDataset(va, False), batch_size=64)

    model = LaneNet(a.arch, pretrained=not a.no_pretrained).to(device)
    if a.init_from:
        # Fine-Tuning (seit 2026-12-14): Gewichte eines früheren Laufs als Startpunkt statt ImageNet
        init = os.path.join(a.init_from, 'best.pt') if os.path.isdir(a.init_from) else a.init_from
        model.load_state_dict(torch.load(init, map_location=device, weights_only=True))
        say(f'Fine-Tuning: Start mit {init} (Lernrate {a.lr})')
    n_par = sum(p.numel() for p in model.parameters())
    say(f'Parameter: {n_par / 1e6:.2f} Mio.')
    opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.epochs)
    loss_fn = nn.SmoothL1Loss(reduction='none', beta=0.1)
    wts = torch.tensor([1.0, a.curve_weight], device=device)

    # Vergleichswert: immer den Mittelwert der Trainingslabels vorhersagen
    mean_lbl = np.array([[s['offset'], s['curve']] for s in tr]).mean(axis=0)
    base = np.abs(np.array([[s['offset'], s['curve']] for s in va]) - mean_lbl).mean(axis=0)
    say(f'Vergleich «immer Mittelwert»: MAE offset {base[0]:.3f}, curve {base[1]:.3f}')

    best, best_ep = float('inf'), -1
    for ep in range(1, a.epochs + 1):
        model.train()
        tot, n = 0.0, 0
        for x, y in dl_tr:
            x, y = x.to(device), y.to(device)
            loss = (loss_fn(model(x), y) * wts).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
            tot += loss.item() * len(x)
            n += len(x)
        sched.step()
        _, _, mae = evaluate(model, dl_va, device)
        score = mae[0] + a.curve_weight * mae[1]
        mark = ''
        if score < best:
            best, best_ep = score, ep
            torch.save(model.state_dict(), os.path.join(run, 'best.pt'))
            mark = '  *'
        say(f'Epoche {ep:3d}  Loss {tot / n:.4f}  Val-MAE offset {mae[0]:.3f}  curve {mae[1]:.3f}{mark}')

    model.load_state_dict(torch.load(os.path.join(run, 'best.pt'), map_location=device, weights_only=True))
    p, y, mae = evaluate(model, dl_va, device)
    save_plot(p, y, va, os.path.join(run, 'val_plot.png'))
    per_drive = {}
    for d in sorted({s['drive'] for s in va}):
        idx = [i for i, s in enumerate(va) if s['drive'] == d]
        per_drive[d] = float(np.abs(p[idx, 0] - y[idx, 0]).mean())
        say(f'  Val-MAE {d}: {per_drive[d]:.3f} ({len(idx)} Bilder)')
    onnx_path = os.path.join(run, 'model.onnx')
    diff, ms = export_onnx(model, onnx_path)
    say(f'Bestes Modell: Epoche {best_ep}, Val-MAE offset {mae[0]:.3f} (Vergleich {base[0]:.3f}), '
        f'curve {mae[1]:.3f} (Vergleich {base[1]:.3f})')
    say(f'ONNX: {onnx_path}  max. Abweichung zu PyTorch {diff:.2e}  '
        f'({"OK" if diff < 1e-3 else "PRÜFEN"}), {ms:.1f} ms/Bild auf diesem Rechner (CPU)')
    # val_mae/baseline_mae behalten die Schlüssel offset/curve (= Ausgang 0/1), ml_cycle.sh liest sie so
    outputs = ['steer', 'curve_ahead'] if a.target in ('hand', 'mix') else ['offset', 'curve']
    info = dict(mp.meta(), arch=a.arch, pretrained=not a.no_pretrained, outputs=outputs, target=a.target,
                steer_lead=a.steer_lead if a.target in ('hand', 'mix') else None,
                val_mae={'offset': float(mae[0]), 'curve': float(mae[1])},
                baseline_mae={'offset': float(base[0]), 'curve': float(base[1])},
                train_drives=sorted({s['drive'] for s in tr}), val_drives=sorted({s['drive'] for s in va}),
                n_train=len(tr), n_val=len(va), epochs=a.epochs, best_epoch=best_ep,
                init_from=a.init_from, lr=a.lr, val_mae_per_drive=per_drive,
                created=time.strftime('%Y-%m-%d %H:%M'), torch=torch.__version__)
    with open(os.path.join(run, 'model.json'), 'w') as f:
        json.dump(info, f, indent=2)
    say(f'Fertig: {run}')


if __name__ == '__main__':
    main()
