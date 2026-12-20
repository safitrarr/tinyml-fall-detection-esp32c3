"""Analisis log deteksi_jatuh_v3 sesuai protokol Fase 7."""

import argparse
import csv
import json
import math
import re
import statistics
from collections import Counter
from dataclasses import dataclass
from pathlib import Path


START_MS = 4_000
INTERVAL_MS = 10_000
THRESHOLD = 0.50
FALL_SCENARIOS = {"F01", "F05", "F08", "F10", "F13"}
ADL_SCENARIOS = {"ADL-RUMAH", "ADL-AKTIF"}
LOG_COLUMNS = {
    "tipe", "t_ms", "t_sampel_ms", "p", "infer_ms", "total_ms", "n_window",
    "n_alarm", "tick_terlewat", "error_i2c",
}
REGISTER_COLUMNS = {
    "id_sesi", "kode_subjek", "kelas", "skenario", "ulangan", "kode_unit",
    "nama_log", "nama_video", "status_acuan", "interval_dikecualikan",
    "id_sesi_awal", "catatan",
}


@dataclass(frozen=True)
class Row:
    number: int
    kind: str
    decision_ms: int
    sample_ms: int
    score: float
    infer_ms: float
    total_ms: float
    windows: int
    alarms: int
    missed: int
    i2c_errors: int


def read_register(path):
    sessions = []
    seen = set()
    with path.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        if not REGISTER_COLUMNS.issubset(reader.fieldnames or ()):
            raise ValueError("Kolom register tidak sesuai templat.")
        for entry in reader:
            if None in entry or any(entry[key] is None for key in REGISTER_COLUMNS):
                raise ValueError(f"Jumlah kolom register salah di baris {reader.line_num}.")
            session = {key: entry[key].strip() for key in sorted(REGISTER_COLUMNS)}
            identifier = session["id_sesi"]
            if not re.fullmatch(r"[A-Za-z0-9_-]+", identifier) or identifier in seen:
                raise ValueError(f"ID sesi kosong, tidak aman, atau berulang: {identifier!r}")
            seen.add(identifier)
            if not re.fullmatch(r"U0[1-4]", session["kode_subjek"]):
                raise ValueError(f"{identifier}: kode subjek harus U01–U04.")
            if not session["kode_unit"]:
                raise ValueError(f"{identifier}: isi kode unit.")
            label = session["kelas"]
            scenario = session["skenario"]
            retry = int(session["ulangan"])
            fall = label == "FALL" and scenario in FALL_SCENARIOS and 1 <= retry <= 5
            adl = label == "ADL" and scenario in ADL_SCENARIOS and retry == 1
            if not (fall or adl):
                raise ValueError(f"{identifier}: kombinasi kelas, skenario, dan ulangan tidak sah.")
            status = session["status_acuan"]
            if status not in {"sah", "terputus", "tidak_sah"}:
                raise ValueError(f"{identifier}: status acuan tidak dikenal.")
            omitted = session["interval_dikecualikan"]
            exclusions = {int(value) for value in omitted.split("|")} if omitted else set()
            count = 1 if fall else 18
            if exclusions - set(range(1, count + 1)) or (status == "terputus" and not exclusions):
                raise ValueError(f"{identifier}: indeks pengecualian tidak sah atau belum diisi.")
            original = session["nama_log"]
            if (original or status != "tidak_sah") and not re.fullmatch(r"LOG_\d{3}\.csv", original):
                raise ValueError(f"{identifier}: nama log asli tidak sesuai pola LOG_NNN.csv.")
            sessions.append((session, count, exclusions))
    if not sessions:
        raise ValueError("Register belum berisi sesi pengujian.")
    for session, _, _ in sessions:
        prior = session["id_sesi_awal"]
        if prior and (prior not in seen or prior == session["id_sesi"]):
            raise ValueError(f"{session['id_sesi']}: rujukan sesi awal tidak sah.")
    return sessions


def read_log(path, original):
    with path.open(encoding="utf-8-sig", newline="") as file:
        header = file.readline().strip()
        metadata = dict(re.findall(r"(\w+)=([^\s]+)", header))
        expected = {"file": f"/{original}", "konfirmasi": "1", "cooldown_ms": "5000", "infer_tiap": "50_sampel"}
        if not header.startswith("# deteksi_jatuh_v3 ") or any(
            metadata.get(key) != value for key, value in expected.items()
        ) or float(metadata.get("threshold", "nan")) != THRESHOLD:
            raise ValueError("Header firmware, nama asli, atau konfigurasi sesi tidak cocok.")
        start = int(metadata["sesi_mulai_ms"])
        if start < 0:
            raise ValueError("Waktu sesi negatif.")
        reader = csv.DictReader(file)
        if not LOG_COLUMNS.issubset(reader.fieldnames or ()):
            raise ValueError("Kolom log tidak lengkap.")
        windows = []
        alarms = []
        malformed = 0
        previous = None
        for source in reader:
            kind = source.get("tipe")
            try:
                if None in source or kind not in {"W", "A"}:
                    raise ValueError
                row = Row(
                    reader.line_num + 1, kind, int(source["t_ms"]), int(source["t_sampel_ms"]),
                    float(source["p"]), float(source["infer_ms"]), float(source["total_ms"]),
                    int(source["n_window"]), int(source["n_alarm"]),
                    int(source["tick_terlewat"]), int(source["error_i2c"]),
                )
                if not (0 <= row.sample_ms <= row.decision_ms and row.windows >= 1
                        and min(row.alarms, row.missed, row.i2c_errors) >= 0
                        and 0 <= row.score <= 1 and math.isfinite(row.total_ms)
                        and math.isfinite(row.infer_ms) and 0 <= row.infer_ms <= row.total_ms):
                    raise ValueError
            except (TypeError, ValueError):
                malformed += 1
                continue
            if previous and row.decision_ms < previous.decision_ms:
                raise ValueError("Urutan waktu keputusan mundur. Periksa reset atau penggabungan log.")
            if kind == "W":
                if windows and (row.windows <= windows[-1].windows or row.sample_ms < windows[-1].sample_ms):
                    raise ValueError("Urutan penghitung W atau waktu sampel tidak sah.")
                windows.append(row)
            elif (previous and previous.kind == "W" and row.decision_ms == previous.decision_ms
                  and row.sample_ms == previous.sample_ms and row.windows == previous.windows
                  and row.alarms == previous.alarms + 1 and row.score >= THRESHOLD):
                alarms.append(row)
            else:
                malformed += 1
            previous = row
    return start, windows, alarms, malformed


def assess_interval(windows, alarms, begin, end, min_w, max_gap):
    inside = [row for row in windows if begin <= row.sample_ms < end]
    unique_times = sorted({row.sample_ms for row in inside})
    edges = [begin, *unique_times, end]
    gap = max(right - left for left, right in zip(edges, edges[1:]))
    after = next((row for row in windows if row.sample_ms >= end), None)
    before = next((row for row in reversed(windows) if row.sample_ms < begin), None)
    bounded = [*([before] if before else []), *inside, *([after] if after else [])]
    continuity = all(right.windows == left.windows + 1 for left, right in zip(bounded, bounded[1:]))
    verdict = ""
    if after is None:
        verdict = "batas_akhir_tidak_terbukti"
    elif len(unique_times) < min_w or gap > max_gap or not continuity:
        verdict = "cakupan_w_tidak_layak"

    alarm_before = next((row for row in reversed(windows) if row.decision_ms < begin), None)
    alarm_after = next((row for row in windows if row.decision_ms >= end), None)
    events = [row for row in alarms if begin <= row.decision_ms < end]
    alarm_complete = False
    if alarm_before and alarm_after and alarm_after.alarms >= alarm_before.alarms:
        bracket = [row for row in alarms if alarm_before.number < row.number < alarm_after.number]
        # A follows W in the file, including when the rows share t_ms.
        expected = range(alarm_before.alarms + 1, alarm_after.alarms + 1)
        alarm_complete = len(bracket) == len(expected) and all(
            row.alarms == count for row, count in zip(bracket, expected)
        )
    return inside, len(unique_times), gap, verdict, events, alarm_complete


def ratio(numerator, denominator):
    return numerator / denominator if denominator else None


def classification(rows):
    counts = Counter(row["hasil"] for row in rows)
    tp, tn, fp, fn = [counts[label] for label in ("TP", "TN", "FP", "FN")]
    recall, specificity = ratio(tp, tp + fn), ratio(tn, tn + fp)
    return {
        "TP": tp, "TN": tn, "FP": fp, "FN": fn, "n_fall": tp + fn, "n_adl": tn + fp,
        "akurasi": ratio(tp + tn, tp + tn + fp + fn), "presisi": ratio(tp, tp + fp),
        "recall": recall, "f1": ratio(2 * tp, 2 * tp + fp + fn), "fpr": ratio(fp, tn + fp),
        "balanced_accuracy": (recall + specificity) / 2 if None not in (recall, specificity) else None,
    }


def distribution(values):
    if not values:
        return {"n": 0, "mean": None, "median": None, "sd": None, "min": None, "max": None, "p95": None}
    points = sorted(values)
    position = (len(points) - 1) * 0.95
    low = math.floor(position)
    high = math.ceil(position)
    return {
        "n": len(points), "mean": statistics.mean(points), "median": statistics.median(points),
        "sd": statistics.stdev(points) if len(points) > 1 else None,
        "min": points[0], "max": points[-1],
        "p95": points[low] + (points[high] - points[low]) * (position - low),
    }


def analyze(register, folder, min_w, max_gap):
    sessions, intervals, inferences, alerts = [], [], [], []
    used_slots = set()
    for info, count, exclusions in register:
        identifier = info["id_sesi"]
        label = info["kelas"]
        names = {key: info[key] for key in ("id_sesi", "kode_subjek", "kelas", "skenario", "ulangan")}
        path = folder / f"{identifier}__{info['nama_log']}"
        start, windows, alarms, malformed = None, [], [], 0
        log_reason = ""
        if info["status_acuan"] == "tidak_sah":
            log_reason = "acuan_sesi_tidak_sah"
        else:
            try:
                start, windows, alarms, malformed = read_log(path, info["nama_log"])
            except (OSError, UnicodeError, ValueError, KeyError) as error:
                log_reason = f"log_tidak_dapat_dinilai: {error}"
        sessions.append({**info, "sesi_mulai_ms": start, "w_terbaca": len(windows),
                         "a_terbaca": len(alarms), "baris_abaikan": malformed, "masalah_log": log_reason})
        slot = (info["kode_subjek"], info["skenario"], info["ulangan"])
        slot_used = False
        previous = None
        for index in range(1, count + 1):
            begin = start + START_MS + (index - 1) * INTERVAL_MS if start is not None else None
            end = begin + INTERVAL_MS if begin is not None else None
            reason = log_reason or ("interval_dikecualikan_pengamat" if index in exclusions else "")
            inside, events, n_unique, gap, alarm_complete = [], [], None, None, False
            if not reason:
                inside, n_unique, gap, reason, events, alarm_complete = assess_interval(
                    windows, alarms, begin, end, min_w, max_gap,
                )
            label_result = ""
            sample_count = sum(row.score >= THRESHOLD for row in inside) if not reason else None
            alarm_usable = label == "ADL" and not reason and alarm_complete
            segment = {**names, "interval": index}
            if not reason:
                slot_used = True
                label_result = ("TP" if sample_count else "FN") if label == "FALL" else ("FP" if sample_count else "TN")
                for row in inside:
                    spacing = row.decision_ms - previous.decision_ms if previous and previous.windows + 1 == row.windows else None
                    inferences.append({
                        **segment, "baris_log": row.number, "t_ms": row.decision_ms, "t_sampel_ms": row.sample_ms,
                        "p": row.score, "infer_ms": row.infer_ms, "total_ms": row.total_ms, "selang_w_ms": spacing,
                        "n_window": row.windows, "tick_terlewat": row.missed, "error_i2c": row.i2c_errors,
                    })
                    previous = row
            else:
                previous = None
            for event in events:
                alerts.append({**segment, "baris_log": event.number, "t_ms": event.decision_ms,
                               "n_alarm": event.alarms, "masuk_laju_adl": alarm_usable})
            intervals.append({
                **segment, "awal_ms": begin, "akhir_ms": end, "n_w": len(inside), "n_w_waktu_unik": n_unique,
                "jeda_maks_ms": gap, "n_w_positif": sample_count, "hasil": label_result, "alasan_eksklusi": reason,
                "cakupan_a_adl_ms": INTERVAL_MS if alarm_usable else 0,
                "n_a_untuk_laju_adl": len(events) if alarm_usable else None,
            })
        if slot_used and slot in used_slots:
            raise ValueError(f"{identifier}: dua sesi layak untuk slot yang sama. Periksa register dan ulangan.")
        if slot_used:
            used_slots.add(slot)
    return sessions, intervals, inferences, alerts


def summarize(sessions, intervals, inferences, min_w, max_gap):
    exposure = sum(row["cakupan_a_adl_ms"] for row in intervals)
    triggers = sum(row["n_a_untuk_laju_adl"] or 0 for row in intervals)
    timing = {
        name: {
            field: distribution([row[field] for row in inferences if row[field] is not None and (label is None or row["kelas"] == label)])
            for field in ("infer_ms", "total_ms", "selang_w_ms")
        }
        for name, label in (("gabungan", None), ("FALL", "FALL"), ("ADL", "ADL"))
    }
    return {
        "parameter": {"awal_rel_ms": START_MS, "interval_ms": INTERVAL_MS, "ambang": THRESHOLD,
                      "min_w_waktu_unik": min_w, "max_gap_ms": max_gap},
        "n_sesi_tercatat": len(sessions),
        "interval_tercatat": dict(Counter(row["kelas"] for row in intervals)),
        "eksklusi": dict(Counter(row["alasan_eksklusi"] for row in intervals if row["alasan_eksklusi"])),
        "klasifikasi": classification(intervals),
        "per_subjek": {key: classification([r for r in intervals if r["kode_subjek"] == key])
                       for key in sorted({r["kode_subjek"] for r in intervals})},
        "per_skenario": {key: classification([r for r in intervals if r["skenario"] == key])
                         for key in sorted({r["skenario"] for r in intervals})},
        "waktu_ms": timing,
        "pemicu_alarm_adl": {"n_a": triggers if exposure else None, "durasi_ms": exposure,
                             "durasi_jam": exposure / 3_600_000, "per_jam": ratio(triggers * 3_600_000, exposure)},
    }


def write_csv(path, rows, fields_when_empty=()):
    with path.open("w", encoding="utf-8-sig", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]) if rows else fields_when_empty)
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--register", type=Path, required=True)
    parser.add_argument("--logs", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True, help="Direktori keluaran baru.")
    parser.add_argument("--min-w", type=int, required=True, help="Minimum waktu sampel valid unik per interval.")
    parser.add_argument("--max-gap-ms", type=int, required=True, help="Maksimum jeda sesuai hasil uji coba.")
    args = parser.parse_args()
    if args.min_w < 1 or not 0 < args.max_gap_ms <= INTERVAL_MS:
        parser.error("Batas cakupan tidak sah.")
    if not args.logs.is_dir() or args.output.exists():
        parser.error("Folder log harus tersedia dan folder keluaran harus baru.")
    try:
        register = read_register(args.register)
        sessions, intervals, inferences, alerts = analyze(register, args.logs, args.min_w, args.max_gap_ms)
        summary = summarize(sessions, intervals, inferences, args.min_w, args.max_gap_ms)
        args.output.mkdir(parents=True)
        write_csv(args.output / "session_details.csv", sessions)
        write_csv(args.output / "interval_details.csv", intervals)
        names = ("id_sesi", "kode_subjek", "kelas", "skenario", "ulangan", "interval", "baris_log", "t_ms")
        write_csv(args.output / "inference_events.csv", inferences, names + (
            "t_sampel_ms", "p", "infer_ms", "total_ms", "selang_w_ms", "n_window", "tick_terlewat", "error_i2c",
        ))
        write_csv(args.output / "alarm_events.csv", alerts, names + ("n_alarm", "masuk_laju_adl"))
        (args.output / "device_test_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
                                                   encoding="utf-8")
    except (OSError, ValueError) as error:
        parser.exit(2, f"Analisis gagal: {error}\n")
    print(f"Hasil analisis: {args.output}")


if __name__ == "__main__":
    main()
