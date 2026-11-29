#!/usr/bin/env python3
"""
Post-procesador G-code — Creality Hi Combo + DFS (Direct Feed System)
=======================================================================
Propósito:
  Inserta una secuencia de retracción de filamento hacia el DFS al final
  del archivo G-code, justo antes de que el nozzle se apague.
  Esto evita:
    • Goteo del nozzle al final de la impresión.
    • Punta "enchampionada" (mushroom) que atasca la re-carga del DFS.
    • Errores FR2849 / timeout al recargar el próximo color.

Uso:
  Desde OrcaSlicer / Creality Print → Script de post-procesamiento:
    python "ruta\postprocess_hi_combo_dfs_retract.py" "[output_filepath]"

  Desde terminal (prueba manual):
    python postprocess_hi_combo_dfs_retract.py archivo.gcode

Parámetros ajustables (sección CONFIG más abajo).
"""

import sys
import os
import re
import shutil
from datetime import datetime

# ─────────────────────────── CONFIG ───────────────────────────────────────────
# Ajustá estos valores según tu setup físico.

# Distancia mínima a subir en Z antes de retraer (mm)
Z_HOP_MM = 5.0
# Velocidad del Z-hop (mm/min)
Z_HOP_SPEED = 3000

# Posición de estacionamiento del cabezal (absoluta, mm)
PARK_X = 10
PARK_Y = 220
PARK_SPEED = 12000

# ── Secuencia de retracción hacia el DFS ──────────────────────────────────────
# La ruta del filamento en el Hi Combo es:
#   Nozzle → Heatbreak → Extrusor directo → PTFE → Buffer → DFS
#
# Paso 1 — pequeño push para limpiar presión residual del nozzle.
PRESSURE_PURGE_MM   = 2.0
PRESSURE_PURGE_SPD  = 300        # mm/min (lento, suave)

# Paso 2 — retracción rápida para "chasquear" la punta fuera de la zona caliente.
#   ~18-20 mm saca el filamento del heatbreak y zona de fusión.
SNAP_RETRACT_MM     = 20.0
SNAP_RETRACT_SPD    = 3600       # mm/min (~60 mm/s)

# Paso 3 — pausa para que la punta se enfríe y quede puntiaguda (no redondeada).
COOLING_DWELL_MS    = 2000       # milisegundos

# Paso 4 — retracción larga hasta sacar el filamento del extrusor y dejarlo
#   en la zona del buffer/DFS.  Ajustá según la longitud de tu PTFE.
#   En el Hi Combo, la distancia extrusor → entrada del buffer ronda los 60-80 mm.
LONG_RETRACT_MM     = 70.0
LONG_RETRACT_SPD    = 1200       # mm/min (controlado para no doblar la punta)

# Temperatura a la que se hace la retracción (si ya está más fría, se salta).
#   None = no cambia temperatura, usa la que tenía el sliceo.
RETRACT_TEMP        = None       # Ej: 200  (°C, PLA)

# Apagar ventilador de capa al final
TURN_OFF_PARTS_FAN  = True

# ─────────────────────────────────────────────────────────────────────────────

HEADER = f"""\
; ─────────────────────────────────────────────────────────────────────────────
; POST-PROCESADO: Retracción DFS — Creality Hi Combo
; Generado: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}
; Script  : postprocess_hi_combo_dfs_retract.py
; ─────────────────────────────────────────────────────────────────────────────"""

def build_dfs_retract_block() -> str:
    """Construye el bloque G-code de retracción hacia el DFS."""
    lines = [
        HEADER,
        "",
        "; == 1. Alejar cabezal del print (Z-hop) ==",
        "G91                            ; posicionamiento relativo",
        f"G1 Z{Z_HOP_MM:.2f} F{Z_HOP_SPEED}  ; subir {Z_HOP_MM} mm",
        "G90                            ; volver a posicionamiento absoluto",
        "",
        "; == 2. Estacionar cabezal ==",
        f"G0 X{PARK_X} Y{PARK_Y} F{PARK_SPEED}  ; posición de parking",
        "",
        "; == 3. Retracción hacia el DFS ==",
        "M83                            ; extrusor en modo relativo",
    ]

    if RETRACT_TEMP is not None:
        lines += [
            f"M104 S{RETRACT_TEMP}              ; temperatura de retracción",
            f"M109 S{RETRACT_TEMP}              ; esperar temperatura",
        ]

    lines += [
        "",
        "; 3a. Push suave — limpiar presión residual del nozzle",
        f"G1 E{PRESSURE_PURGE_MM:.2f} F{PRESSURE_PURGE_SPD}  ; empujar {PRESSURE_PURGE_MM} mm",
        "",
        "; 3b. Snap retract — sacar punta de la zona caliente rápidamente",
        f"G1 E-{SNAP_RETRACT_MM:.2f} F{SNAP_RETRACT_SPD}  ; retraer {SNAP_RETRACT_MM} mm (snap)",
        "",
        f"; 3c. Dwell — enfriar punta {COOLING_DWELL_MS} ms para forma puntiaguda",
        f"G4 P{COOLING_DWELL_MS}",
        "",
        "; 3d. Long retract — llevar filamento hasta el DFS / buffer",
        f"G1 E-{LONG_RETRACT_MM:.2f} F{LONG_RETRACT_SPD}  ; retraer {LONG_RETRACT_MM} mm hacia DFS",
        "",
        "M82                            ; extrusor de vuelta a modo absoluto",
        "",
        "; == 4. Apagado ==",
        "M104 S0                        ; apagar hotend",
        "M140 S0                        ; apagar cama caliente",
    ]

    if TURN_OFF_PARTS_FAN:
        lines.append("M107                           ; apagar ventilador de capa")

    lines += [
        "M84                            ; apagar motores",
        "; ─────────────────────────────────────────────────────────────────────────────",
        "",
    ]

    return "\n".join(lines)


def find_end_print_position(gcode_lines: list[str]) -> int:
    """
    Busca el mejor punto de inserción:
      1. Macro END_PRINT de Klipper (la más segura — insertar ANTES).
      2. M104 S0 (apagado del hotend) — insertar ANTES.
      3. Final del archivo.
    Devuelve el índice de línea donde insertar.
    """
    end_print_re   = re.compile(r'^\s*END_PRINT\b', re.IGNORECASE)
    hotend_off_re  = re.compile(r'^\s*M104\s+S0\b', re.IGNORECASE)

    for i, line in enumerate(gcode_lines):
        if end_print_re.match(line):
            return i   # insertar justo antes del END_PRINT
    for i, line in enumerate(gcode_lines):
        if hotend_off_re.match(line):
            return i   # insertar justo antes del M104 S0
    return len(gcode_lines)   # al final si no se encontró nada


def already_processed(gcode_lines: list[str]) -> bool:
    """Detecta si el script ya fue aplicado (evita doble procesado)."""
    marker = "POST-PROCESADO: Retracción DFS"
    return any(marker in line for line in gcode_lines[:60])


def process_file(filepath: str) -> None:
    if not os.path.isfile(filepath):
        print(f"[ERROR] Archivo no encontrado: {filepath}")
        sys.exit(1)

    with open(filepath, 'r', encoding='utf-8', errors='replace') as f:
        lines = f.readlines()

    # Guardar copia de seguridad
    backup = filepath + ".bak"
    shutil.copy2(filepath, backup)
    print(f"[INFO] Backup creado: {backup}")

    if already_processed(lines):
        print("[WARN] El archivo ya fue post-procesado. Se omite.")
        return

    insert_at = find_end_print_position(lines)

    if insert_at == len(lines):
        print("[INFO] No se encontró END_PRINT ni M104 S0 — insertando al final.")
    else:
        print(f"[INFO] Insertando retracción DFS antes de la línea {insert_at + 1}: "
              f"{lines[insert_at].strip()}")

    retract_block = build_dfs_retract_block()
    retract_lines = [l + "\n" for l in retract_block.splitlines()]

    new_lines = lines[:insert_at] + retract_lines + lines[insert_at:]

    with open(filepath, 'w', encoding='utf-8') as f:
        f.writelines(new_lines)

    print(f"[OK] Post-procesado completado → {filepath}")
    print(f"     Retracción DFS insertada en línea {insert_at + 1}")
    print(f"       Push purge   : {PRESSURE_PURGE_MM} mm @ {PRESSURE_PURGE_SPD} mm/min")
    print(f"       Snap retract : {SNAP_RETRACT_MM} mm @ {SNAP_RETRACT_SPD} mm/min")
    print(f"       Dwell        : {COOLING_DWELL_MS} ms")
    print(f"       Long retract : {LONG_RETRACT_MM} mm @ {LONG_RETRACT_SPD} mm/min")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Uso: python postprocess_hi_combo_dfs_retract.py <archivo.gcode>")
        sys.exit(1)

    process_file(sys.argv[1])
