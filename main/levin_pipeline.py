"""
Pipeline complet Levin -> TFLite Micro
"""
import numpy as np
import pandas as pd
import os, json
os.environ['TF_CPP_MIN_LOG_LEVEL'] = '3'

import tensorflow as tf
from tensorflow import keras
from sklearn.model_selection import GroupShuffleSplit
from sklearn.metrics import classification_report
from sklearn.preprocessing import StandardScaler

# ================================================================
# STEP 1: INCARCARE SI DECODARE DATE LEVIN
# ================================================================

# Rotation matrix pentru alinierea axelor dispozitivului cu axa vehiculului
# Valorile reale vin din calibrare fizica a montarii dispozitivului
R = np.eye(3)  # identity = dispozitiv montat "drept"; ajusteaza dupa montaj

def convert_acc_hex(x_hex):
    """Converteste 2 caractere hex -> float G (din DataDescription Levin)"""
    x = int(x_hex, 16)
    if x > 127:
        x = x - 256
    return np.float32(x * 0.01536)

def convert_mag_hex(x_hex):
    """Converteste 4 caractere hex -> float Tesla"""
    x = int(x_hex, 16)
    if x > 32767:
        x = x - 65536
    return np.float32(x * 0.00048828125)

def decode_acc_row(hex_str):
    """
    Decodeaza un rand accData (162 chars) in:
    - mag: (3,) float
    - acc: (25, 3) float [G]
    Returns None daca formatul e invalid.
    """
    if not isinstance(hex_str, str) or len(hex_str) != 162:
        return None, None

    # Primii 12 chars = magnetometru (3 x 4 hex)
    mx = convert_mag_hex(hex_str[0:4])
    my = convert_mag_hex(hex_str[4:8])
    mz = convert_mag_hex(hex_str[8:12])
    mag = np.array([mx, my, mz], dtype=np.float32)

    # Urmatorii 150 chars = 25 sample-uri x 3 axe x 2 hex
    acc_part = hex_str[12:]
    samples = []
    for i in range(0, 150, 6):
        x = convert_acc_hex(acc_part[i:i+2])
        y = convert_acc_hex(acc_part[i+2:i+4])
        z = convert_acc_hex(acc_part[i+4:i+6])
        # Aplicam rotation matrix
        v = R @ np.array([x, y, z])
        samples.append(v)

    return mag, np.array(samples, dtype=np.float32)  # (25, 3)

def load_levin(obd_path, acc_path):
    """
    Incarca si aliniaza OBD (1Hz) si ACC (25Hz) din fisierele Levin.
    Returneaza DataFrame aliniat cu timestamp comun.
    """
    print(f"[LOAD] OBD: {obd_path}")
    obd = pd.read_csv(obd_path, parse_dates=['timestamp'])
    print(f"       {len(obd)} randuri OBD, coloane: {list(obd.columns)}")

    print(f"[LOAD] ACC: {acc_path}")
    acc = pd.read_csv(acc_path, parse_dates=['timestamp'])
    print(f"       {len(acc)} randuri ACC")

    # Decodare hex -> numpy arrays
    print("[DECODE] Decodare accelerometru hex...")
    decoded_mags, decoded_accs = [], []
    valid_mask = []
    for _, row in acc.iterrows():
        mag, ac = decode_acc_row(row['accData'])
        if ac is not None:
            decoded_mags.append(mag)
            decoded_accs.append(ac)
            valid_mask.append(True)
        else:
            decoded_mags.append(np.zeros(3))
            decoded_accs.append(np.zeros((25, 3)))
            valid_mask.append(False)

    acc = acc[valid_mask].reset_index(drop=True)
    decoded_accs = [a for a, v in zip(decoded_accs, valid_mask) if v]
    decoded_mags = [m for m, v in zip(decoded_mags, valid_mask) if v]

    # Adaugam coloane decodate la acc DataFrame
    acc['ax_arr'] = decoded_accs   # lista de (25,3) arrays - stocat ca object
    acc['mx']     = [m[0] for m in decoded_mags]
    acc['my']     = [m[1] for m in decoded_mags]
    acc['mz']     = [m[2] for m in decoded_mags]

    print(f"[DECODE] {len(acc)} randuri valide din ACC")

    # Merge pe timestamp exact (ambele la 1Hz pentru aliniere)
    # OBD e la 1Hz, ACC e la 1Hz dar contine 25 sample-uri per rand
    merged = pd.merge(
        obd[['device_id','timestamp','trip_id','gps_speed','battery',
             'cTemp','dtc','eLoad','iat','imap','maf','rpm','speed',
             'tAdv','tPos']],
        acc[['device_id','timestamp','trip_id','ax_arr','mx','my','mz']],
        on=['device_id','timestamp','trip_id'],
        how='inner'
    )
    print(f"[MERGE] {len(merged)} randuri aliniate (OBD ∩ ACC)")
    return merged

# ================================================================
# STEP 2: EXTRAGERE FEATURES DIN FEREASTRA
# ================================================================

def extract_window_features(window_rows):
    """
    Din W randuri aliniate (fiecare cu 25 sample-uri IMU),
    extrage features pentru modelele de clasificare si uzura.
    W = 2 -> fereastra 2s = 50 sample-uri (suficient pt virajuri)
    W = 5 -> fereastra 5s = 125 sample-uri (pt wear)
    """
    # Concatenam toate sample-urile IMU din fereastra
    all_samples = np.vstack([row for row in window_rows['ax_arr']])
    # all_samples shape: (W*25, 3)

    ax = all_samples[:, 0]
    ay = all_samples[:, 1]
    az = all_samples[:, 2]

    # Yaw rate proxy: derivata magnetometrului
    mz_series = window_rows['mz'].values
    gz_proxy   = np.gradient(mz_series) * 25   # scalat la 25Hz

    # OBD medii in fereastra
    rpm_mean   = window_rows['rpm'].mean()
    speed_mean = window_rows['speed'].mean()
    ctemp_mean = window_rows['cTemp'].mean()
    eload_mean = window_rows['eLoad'].mean()
    maf_mean   = window_rows['maf'].mean()
    tadv_mean  = window_rows['tAdv'].mean()

    # ── Features driving events (12) ──────────────────────────────
    driving = np.array([
        ax.mean(),                          # 0 ax_mean
        ay.mean(),                          # 1 ay_mean
        az.mean(),                          # 2 az_mean
        ax.std() + 1e-8,                    # 3 ax_std
        ay.std() + 1e-8,                    # 4 ay_std
        az.std() + 1e-8,                    # 5 az_std
        np.abs(ax).max(),                   # 6 ax_peak
        np.abs(ay).max(),                   # 7 ay_peak
        gz_proxy.mean(),                    # 8 gz_mean (proxy)
        gz_proxy.std() + 1e-8,              # 9 gz_std
        np.sqrt(np.mean(np.diff(ax)**2)),   # 10 jerk_x
        np.sqrt(np.mean(np.diff(ay)**2)),   # 11 jerk_y
    ], dtype=np.float32)

    # ── Features wear estimator (10) ──────────────────────────────
    # Vibratie verticala (az) e cel mai relevant pentru suspensie
    az_minus_g = az - 1.0   # eliminam gravitatia
    wear = np.array([
        np.sqrt(np.mean(az_minus_g**2)),    # 0 vib_rms_z
        np.abs(az_minus_g).max(),           # 1 vib_peak_z
        float(ax.mean() < -0.20),           # 2 hard_brake_flag (proxy)
        np.clip(rpm_mean / 6500.0, 0, 1),   # 3 rpm_norm
        np.clip(rpm_mean / 5000.0 > 1, 0, 1), # 4 rpm_over5k
        np.clip((ctemp_mean - 40) / 80, 0, 1), # 5 temp_norm
        np.clip(eload_mean / 100, 0, 1),    # 6 load_norm
        np.clip(speed_mean / 120, 0, 1),    # 7 speed_norm
        np.clip(maf_mean / 60, 0, 1),       # 8 maf_norm
        np.clip(np.abs(ay).max() / 0.8, 0, 1), # 9 lateral_g_norm
    ], dtype=np.float32)

    return driving, wear

def label_event(driving_feat):
    """Etichetare bazata pe praguri din features."""
    ax_mean = driving_feat[0]
    ay_peak = driving_feat[7]
    jerk_y  = driving_feat[11]

    if ax_mean < -0.28 and ay_peak > 0.22:
        return 3   # FRANARE_IN_VIRAJ
    if ay_peak > 0.48:
        return 2   # VIRAJ_AGRESIV
    if ay_peak > 0.18 or jerk_y > 0.25:
        return 1   # VIRAJ_BRUSC
    return 0       # NORMAL

def build_dataset(merged_df, window_obd=2, step=1):
    """
    Fereastra gliasanta pe date aliniate.
    window_obd=2 -> 2 secunde = 50 sample-uri IMU
    """
    X_drv, X_wear, y_drv, trip_ids = [], [], [], []

    for trip_id, trip in merged_df.groupby('trip_id'):
        trip = trip.sort_values('timestamp').reset_index(drop=True)
        n = len(trip)
        if n < window_obd:
            continue

        for start in range(0, n - window_obd, step):
            win = trip.iloc[start:start + window_obd]
            drv_feat, wear_feat = extract_window_features(win)
            label = label_event(drv_feat)

            X_drv.append(drv_feat)
            X_wear.append(wear_feat)
            y_drv.append(label)
            trip_ids.append(trip_id)

    return (np.array(X_drv, dtype=np.float32),
            np.array(X_wear, dtype=np.float32),
            np.array(y_drv, dtype=np.int32),
            np.array(trip_ids))

# ================================================================
# STEP 3: MODELE
# ================================================================

def build_driving_model(n_feat=12, n_cls=4):
    m = keras.Sequential([
        keras.layers.Input(shape=(n_feat,)),
        keras.layers.Dense(24, activation='relu',
                           kernel_regularizer=keras.regularizers.l2(1e-4)),
        keras.layers.BatchNormalization(),
        keras.layers.Dropout(0.2),
        keras.layers.Dense(16, activation='relu'),
        keras.layers.Dense(n_cls, activation='softmax'),
    ], name='driving_events')
    m.compile(optimizer=keras.optimizers.Adam(5e-4),
              loss='sparse_categorical_crossentropy', metrics=['accuracy'])
    return m

def build_wear_model(n_feat=10):
    inp = keras.Input(shape=(n_feat,), name='features')
    x   = keras.layers.Dense(32, activation='relu')(inp)
    x   = keras.layers.BatchNormalization()(x)
    x   = keras.layers.Dense(16, activation='relu')(x)
    out = keras.layers.Concatenate()([
        keras.layers.Dense(1, activation='sigmoid', name='susp')(x),
        keras.layers.Dense(1, activation='sigmoid', name='brake')(x),
        keras.layers.Dense(1, activation='sigmoid', name='drive')(x),
    ])
    m = keras.Model(inp, out, name='wear_flat')
    m.compile(optimizer='adam', loss='mse', metrics=['mae'])
    return m

def to_tflite_int8(model, calib_data, name):
    def rep():
        for i in range(min(200, len(calib_data))):
            yield [calib_data[i:i+1]]
    c = tf.lite.TFLiteConverter.from_keras_model(model)
    c.optimizations = [tf.lite.Optimize.DEFAULT]
    c.representative_dataset = rep
    c.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]
    c.inference_input_type  = tf.int8
    c.inference_output_type = tf.int8
    tfl = c.convert()
    path = f'/tmp/{name}.tflite'
    open(path,'wb').write(tfl)
    print(f"  {name}.tflite: {len(tfl)/1024:.1f} KB")
    return tfl

def to_c_header(data, var, path):
    lines = ['#include <stdint.h>', f'// {len(data)} bytes',
             f'alignas(8) const uint8_t {var}[] = {{']
    for i in range(0, len(data), 16):
        lines.append('  ' + ', '.join(f'0x{b:02x}' for b in data[i:i+16]) + ',')
    lines += [f'}};', f'const int {var}_len = {len(data)};']
    open(path,'w').write('\n'.join(lines))

def params_header(params, path):
    lines = ['#pragma once']
    for k, v in params.items():
        vals = ', '.join(f'{x:.8f}f' for x in v)
        lines.append(f'const float {k}[] = {{{vals}}};')
    open(path,'w').write('\n'.join(lines))

# ================================================================
# MAIN
# ================================================================
import argparse
ap = argparse.ArgumentParser()
ap.add_argument('--obd',  default='/tmp/levin_synthetic/obd_data.csv')
ap.add_argument('--acc',  default='/tmp/levin_synthetic/acc_data.csv')
ap.add_argument('--out',  default='/tmp/levin_out')
args = ap.parse_args()

os.makedirs(args.out, exist_ok=True)
np.random.seed(42); tf.random.set_seed(42)

# ── 1. Incarcare date ─────────────────────────────────────────────
merged = load_levin(args.obd, args.acc)

# ── 2. Extragere features ─────────────────────────────────────────
print("\n[FEATURES] Extragere cu fereastra 2s, pas 1s...")
X_drv, X_wear, y_drv, trip_ids = build_dataset(merged, window_obd=2, step=1)
print(f"  X_drv:  {X_drv.shape}   labels: {np.bincount(y_drv)}")
print(f"  X_wear: {X_wear.shape}")

# ── 3. Split pe trip_id (nu pe randuri - evita data leakage) ─────
unique_trips = np.unique(trip_ids)
np.random.shuffle(unique_trips)
train_trips = unique_trips[:int(0.8*len(unique_trips))]
test_trips  = unique_trips[int(0.8*len(unique_trips)):]

tr_mask = np.isin(trip_ids, train_trips)
te_mask = np.isin(trip_ids, test_trips)

X_drv_tr, X_drv_te = X_drv[tr_mask], X_drv[te_mask]
y_drv_tr, y_drv_te = y_drv[tr_mask], y_drv[te_mask]
X_wear_tr, X_wear_te = X_wear[tr_mask], X_wear[te_mask]

print(f"\n  Train trips: {len(train_trips)}  ({tr_mask.sum()} ferestre)")
print(f"  Test  trips: {len(test_trips)}   ({te_mask.sum()} ferestre)")

# ── 4. Normalizare ────────────────────────────────────────────────
dm_mean = X_drv_tr.mean(0).astype(np.float32)
dm_std  = (X_drv_tr.std(0) + 1e-8).astype(np.float32)
wm_mean = X_wear_tr.mean(0).astype(np.float32)
wm_std  = (X_wear_tr.std(0) + 1e-8).astype(np.float32)

Xd_tr_n = ((X_drv_tr - dm_mean) / dm_std).astype(np.float32)
Xd_te_n = ((X_drv_te - dm_mean) / dm_std).astype(np.float32)
Xw_tr_n = ((X_wear_tr - wm_mean) / wm_std).astype(np.float32)
Xw_te_n = ((X_wear_te - wm_mean) / wm_std).astype(np.float32)

# Wear labels: estimate din features (proxy din date OBD+IMU)
def make_wear_labels(X_wear):
    susp  = np.clip(0.55*X_wear[:,0] + 0.35*X_wear[:,1] + 0.10*X_wear[:,9], 0, 1)
    brake = np.clip(0.60*X_wear[:,2] + 0.25*X_wear[:,5] + 0.15*X_wear[:,6], 0, 1)
    drive = np.clip(0.40*X_wear[:,3] + 0.35*X_wear[:,4]*2 + 0.25*X_wear[:,8], 0, 1)
    return np.column_stack([susp, brake, drive]).astype(np.float32)

yw_tr = make_wear_labels(X_wear_tr)
yw_te = make_wear_labels(X_wear_te)

# ── 5. Antrenare Model 1: Driving Events ─────────────────────────
print("\n[MODEL 1] Driving Events Classifier...")
cb = [keras.callbacks.EarlyStopping(patience=15, restore_best_weights=True, verbose=0),
      keras.callbacks.ReduceLROnPlateau(patience=8, factor=0.5, verbose=0)]
m1 = build_driving_model()
m1.fit(Xd_tr_n, y_drv_tr, epochs=100, batch_size=32,
       validation_data=(Xd_te_n, y_drv_te), callbacks=cb, verbose=0)

pred_te = m1.predict(Xd_te_n, verbose=0).argmax(1)
LABELS = ['NORMAL','VIRAJ_BRUSC','VIRAJ_AGRESIV','FRANARE_IN_VIRAJ']
print(classification_report(y_drv_te, pred_te, target_names=LABELS, zero_division=0))

# ── 6. Antrenare Model 2: Wear Estimator ──────────────────────────
print("[MODEL 2] Wear Estimator (3 outputs)...")
cb2 = [keras.callbacks.EarlyStopping(patience=20, restore_best_weights=True, verbose=0)]
m2 = build_wear_model()
m2.fit(Xw_tr_n, yw_tr, epochs=150, batch_size=32,
       validation_data=(Xw_te_n, yw_te), callbacks=cb2, verbose=0)
res = m2.evaluate(Xw_te_n, yw_te, verbose=0)
print(f"  MAE: {res[1]:.4f}")

# ── 7. Export TFLite INT8 ─────────────────────────────────────────
print("\n[EXPORT] TFLite INT8...")
tfl1 = to_tflite_int8(m1, Xd_tr_n, 'driving_events')
tfl2 = to_tflite_int8(m2, Xw_tr_n, 'wear_estimator')

# ── 8. Genereaza C headers ────────────────────────────────────────
out = args.out
to_c_header(tfl1, 'g_driving_model', f'{out}/driving_model_data.h')
to_c_header(tfl2, 'g_wear_model',    f'{out}/wear_model_data.h')
params_header({
    'kDrivingMean': dm_mean, 'kDrivingStd': dm_std,
    'kWearMean':    wm_mean, 'kWearStd':    wm_std,
}, f'{out}/model_params.h')

print(f"\n[DONE] Headers in {out}/")
print(f"  FLASH total: {(len(tfl1)+len(tfl2))/1024:.1f} KB")
print(f"  RAM arene:   ~48 KB")
