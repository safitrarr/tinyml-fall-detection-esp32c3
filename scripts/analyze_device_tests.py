"""Olah CSV pengujian formal Fase 7 sesuai unit evaluasi yang disetujui."""

import argparse
import csv
import hashlib
import json
import math
import re
from collections import Counter
from pathlib import Path

from device_analysis_support import distribution, write_csv


SUBJEK = ("U01", "U02", "U03", "U04")
FALL = ("F01", "F05", "F08")
AMBANG = 0.50
COOLDOWN_MS = 5_000
REG = ("id_sesi", "subjek", "skenario", "kelas_acuan", "ulangan", "log_relatif",
       "nama_log_header", "buzzer_teramati", "sumber_acuan")
LOG = ("tipe", "t_ms", "t_sampel_ms", "p", "puncak_a_g", "puncak_gyro_dps", "infer_ms",
       "total_ms", "push_maks_us", "tick_terlewat", "error_i2c", "n_window", "n_positif",
       "n_normal", "n_alarm")
FLOAT = {"p", "puncak_a_g", "puncak_gyro_dps", "infer_ms", "total_ms"}


def baca_register(path, folder):
    expected = {
        (u, s, str(r))
        for u in SUBJEK for s in (*FALL, "ADL")
        for r in range(1, 2 if s == "ADL" else 6)
    }
    with path.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        if tuple(reader.fieldnames or ()) != REG:
            raise ValueError("Kolom register aktual tidak sesuai skema.")
        rows = list(reader)
    keys = {(row["subjek"], row["skenario"], row["ulangan"]) for row in rows}
    if len(rows) != len(expected) or keys != expected:
        raise ValueError("Register harus mencakup 60 percobaan FALL dan empat sesi ADL unik.")
    for row in rows:
        u, s, r = (row[key] for key in ("subjek", "skenario", "ulangan"))
        sesi = f"{u}-{s}-R{int(r):02}"
        kelas = "ADL" if s == "ADL" else "FALL"
        if row["id_sesi"] != sesi or row["log_relatif"] != f"{u}/{sesi}.csv" or row["kelas_acuan"] != kelas:
            raise ValueError(f"Identitas register tidak konsisten untuk {sesi}.")
    logs = {path.relative_to(folder).as_posix() for path in folder.rglob("*.csv")}
    if logs != {row["log_relatif"] for row in rows}:
        raise ValueError("Inventaris CSV berbeda dari register formal.")
    return sorted(rows, key=lambda r: (r["subjek"], r["kelas_acuan"] == "ADL", r["id_sesi"]))


def baca_log(path, nama_asli):
    raw = path.read_bytes()
    if not raw.endswith(b"\n"):
        raise ValueError(f"{path.name} tidak memiliki akhir baris yang utuh.")
    lines = raw.decode("utf-8-sig").splitlines()
    header = re.fullmatch(
        r"# deteksi_jatuh_v3 file=(/LOG_\d+\.csv) sesi_mulai_ms=(\d+) "
        r"threshold=0\.50 konfirmasi=1 cooldown_ms=5000 infer_tiap=50_sampel", lines[0],
    )
    if not header or header[1] != nama_asli:
        raise ValueError(f"Header tidak cocok dengan versi, konfigurasi, atau register di {path.name}.")
    start = int(header[2])
    reader = csv.DictReader(lines[1:], strict=True)
    if tuple(reader.fieldnames or ()) != LOG:
        raise ValueError(f"Kolom CSV tidak sesuai di {path.name}.")

    windows, alarms = [], []
    n_positif = 0
    alarm_wajib = False
    terakhir = None
    for number, record in enumerate(reader, 3):
        try:
            if None in record or record["tipe"] not in {"W", "A"}:
                raise ValueError("format baris")
            row = {
                key: float(record[key]) if key in FLOAT else int(record[key])
                for key in LOG[1:]
            }
            if not all(math.isfinite(value) and value >= 0 for value in row.values()):
                raise ValueError("angka tidak sah")
            if not (
                row["t_ms"] >= max(start, row["t_sampel_ms"])
                and 0 <= row["p"] <= 1
                and 0 < row["infer_ms"] <= row["total_ms"]
            ):
                raise ValueError("waktu atau skor di luar rentang")
            if terakhir and any(row[k] < terakhir[k] for k in ("t_ms", "tick_terlewat", "error_i2c")):
                raise ValueError("urutan waktu atau diagnostik mundur")
            row["baris_log"] = number
            if record["tipe"] == "W":
                if alarm_wajib:
                    raise ValueError("pemicu A untuk W sebelumnya hilang")
                if windows and any(row[k] <= windows[-1][k] for k in ("t_ms", "t_sampel_ms")):
                    raise ValueError("waktu W berulang atau mundur")
                n_positif += row["p"] >= AMBANG
                n_window = len(windows) + 1
                if (row["n_window"], row["n_positif"], row["n_normal"], row["n_alarm"]) != (
                    n_window, n_positif, n_window - n_positif, len(alarms),
                ):
                    raise ValueError("penghitung W tidak cocok dengan isi log")
                alarm_wajib = row["p"] >= AMBANG and (
                    not alarms or row["t_ms"] - alarms[-1]["t_ms"] >= COOLDOWN_MS
                )
                windows.append(row)
            else:
                if not alarm_wajib or row["n_alarm"] != len(alarms) + 1:
                    raise ValueError("pemicu A tidak sesuai ambang, jeda, atau penghitung")
                if any(row[k] != windows[-1][k] for k in LOG[1:] if k != "n_alarm"):
                    raise ValueError("pemicu A tidak cocok dengan inferensi W")
                alarms.append(row)
                alarm_wajib = False
            terakhir = row
        except (TypeError, ValueError) as error:
            raise ValueError(f"{path.name}, baris {number}: {error}.") from error
    if not windows or alarm_wajib:
        raise ValueError(f"Log {path.name} kosong atau pemicu di akhir log hilang.")
    return start, windows, alarms, hashlib.sha256(raw).hexdigest()


def klasifikasi_fall(sesi, **group):
    detected = sum(s["prediksi_sesi"] == "FALL" for s in sesi)
    return {**group, "percobaan": len(sesi), "terdeteksi": detected,
            "tidak_terdeteksi": len(sesi) - detected, "proporsi_terdeteksi": detected / len(sesi)}


def klasifikasi_adl(sesi, **group):
    windows = sum(s["n_w"] for s in sesi)
    fp = sum(s["n_w_positif"] for s in sesi)
    return {**group, "sesi": len(sesi), "inferensi": windows, "tn_inferensi": windows - fp,
            "fp_inferensi": fp, "fpr_inferensi": fp / windows}


def pemicu(sesi, kelas, subjek):
    count = sum(s["n_a"] for s in sesi)
    exposure = sum(s["rentang_w_ms"] for s in sesi)
    return {"kelas_acuan": kelas, "subjek": subjek, "sesi": len(sesi),
            "sesi_dengan_pemicu": sum(s["n_a"] > 0 for s in sesi), "n_a": count,
            "header_ke_w_akhir_ms": sum(s["header_ke_w_akhir_ms"] for s in sesi),
            "rentang_w_ms": exposure,
            "pemicu_palsu_per_jam": 3_600_000 * count / exposure if kelas == "ADL" and exposure else None}


def analisis(register, folder):
    sesi, inferensi, alarms = [], [], []
    seen = set()
    for info in register:
        start, ws, aa, digest = baca_log(folder / info["log_relatif"], info["nama_log_header"])
        if digest in seen:
            raise ValueError(f"CSV duplikat di {info['log_relatif']}.")
        seen.add(digest)
        tags = {k: info[k] for k in ("id_sesi", "subjek", "skenario", "kelas_acuan")}
        previous = None
        for row in ws:
            gap = row["t_ms"] - previous if previous is not None else None
            inferensi.append({**tags, **row, "selang_w_ms": gap})
            previous = row["t_ms"]
        alarms.extend({**tags, **row, "header_ke_a_ms": row["t_ms"] - start} for row in aa)
        akhir = aa[-1] if aa and aa[-1]["baris_log"] > ws[-1]["baris_log"] else ws[-1]
        sesi.append({
            **info, "sha256": digest, "sesi_mulai_ms": start, "w_pertama_ms": ws[0]["t_ms"],
            "w_terakhir_ms": ws[-1]["t_ms"], "header_ke_w_akhir_ms": ws[-1]["t_ms"] - start,
            "rentang_w_ms": ws[-1]["t_ms"] - ws[0]["t_ms"],
            "n_w": len(ws), "n_w_positif": ws[-1]["n_positif"], "n_a": len(aa),
            "prediksi_sesi": "FALL" if ws[-1]["n_positif"] else "ADL",
            "header_ke_a_pertama_ms": aa[0]["t_ms"] - start if aa else None,
            "a_terakhir_ke_w_akhir_ms": ws[-1]["t_ms"] - aa[-1]["t_ms"] if aa else None,
            "tick_terlewat": akhir["tick_terlewat"], "error_i2c": akhir["error_i2c"],
        })
    fall = [s for s in sesi if s["kelas_acuan"] == "FALL"]
    adl = [s for s in sesi if s["kelas_acuan"] == "ADL"]
    fall_rows = [
        klasifikasi_fall([s for s in fall if (subjek == "Gabungan" or s["subjek"] == subjek)
                         and (skenario == "Gabungan" or s["skenario"] == skenario)],
                        subjek=subjek, skenario=skenario)
        for subjek in (*SUBJEK, "Gabungan") for skenario in (*FALL, "Gabungan")
    ]
    adl_rows = [klasifikasi_adl([s for s in adl if s["subjek"] == u], subjek=u) for u in SUBJEK]
    adl_rows.append(klasifikasi_adl(adl, subjek="Gabungan"))
    counts = Counter((s["kelas_acuan"], s["prediksi_sesi"]) for s in sesi)
    matrix = [{"kelas_acuan": k, "prediksi_FALL": counts[k, "FALL"], "prediksi_ADL": counts[k, "ADL"],
               "jumlah_sesi": sum(counts[k, pred] for pred in ("FALL", "ADL"))} for k in ("FALL", "ADL")]
    time_rows = [
        {"kelas_acuan": label, "ukuran": key, **distribution(
            [w[key] for w in inferensi if w[key] is not None
             and (label == "Gabungan" or w["kelas_acuan"] == label)]
        )}
        for key in ("infer_ms", "total_ms", "selang_w_ms")
        for label in ("FALL", "ADL", "Gabungan")
    ]
    alarm_rows = [pemicu(fall, "FALL", "Gabungan")]
    alarm_rows.extend(pemicu([s for s in adl if s["subjek"] == u], "ADL", u) for u in SUBJEK)
    alarm_rows.append(pemicu(adl, "ADL", "Gabungan"))
    summary = {
        "parameter_log": {"ambang": AMBANG, "konfirmasi": 1, "cooldown_ms": COOLDOWN_MS, "stride_sampel": 50},
        "sesi_teranalisis": len(sesi), "baris_w": len(inferensi), "baris_a": len(alarms),
        "fall_per_percobaan": fall_rows[-1], "adl_per_inferensi": adl_rows[-1],
        "matriks_konfusi_sesi": matrix,
        "proporsi_sesi_tepat": (counts["FALL", "FALL"] + counts["ADL", "ADL"]) / len(sesi),
        "waktu_inferensi": time_rows[:3], "alarm_adl": alarm_rows[-1],
        "cakupan_header_ke_w_akhir_ms": {
            k: distribution([s["header_ke_w_akhir_ms"] for s in rows])
            for k, rows in (("FALL", fall), ("ADL", adl))
        },
        "header_ke_a_pertama_ms": distribution([s["header_ke_a_pertama_ms"] for s in fall
                                                   if s["header_ke_a_pertama_ms"] is not None]),
        "a_terakhir_ke_w_akhir_ms": distribution([s["a_terakhir_ke_w_akhir_ms"] for s in fall
                                                  if s["a_terakhir_ke_w_akhir_ms"] is not None]),
    }
    tables = {
        "sesi": sesi, "inferensi": inferensi, "alarm": alarms, "klasifikasi-fall": fall_rows,
        "klasifikasi-adl": adl_rows, "matriks-konfusi-sesi": matrix, "statistik-waktu": time_rows,
        "ringkasan-pemicu": alarm_rows,
    }
    return tables, summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--register", type=Path, required=True)
    parser.add_argument("--logs", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="Direktori keluaran baru.")
    args = parser.parse_args()
    if not args.logs.is_dir() or args.output.exists():
        parser.error("Folder log harus tersedia dan folder keluaran harus baru.")
    try:
        register = baca_register(args.register, args.logs)
        tables, summary = analisis(register, args.logs)
        summary["sha256_register"] = hashlib.sha256(args.register.read_bytes()).hexdigest()
        args.output.mkdir(parents=True)
        filenames = {
            "sesi": "session_details.csv",
            "inferensi": "inference_events.csv",
            "alarm": "alarm_events.csv",
            "klasifikasi-fall": "fall_classification.csv",
            "klasifikasi-adl": "adl_classification.csv",
            "matriks-konfusi-sesi": "session_confusion_matrix.csv",
            "statistik-waktu": "inference_timing_statistics.csv",
            "ringkasan-pemicu": "alarm_summary.csv",
        }
        for name, rows in tables.items():
            write_csv(args.output / filenames[name], rows)
        (args.output / "device_test_summary.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8",
        )
    except (OSError, ValueError, csv.Error) as error:
        parser.exit(2, f"Analisis gagal: {error}\n")
    print(f"Hasil analisis: {args.output}")


if __name__ == "__main__":
    main()
