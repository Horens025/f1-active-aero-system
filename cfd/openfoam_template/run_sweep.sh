#!/usr/bin/env bash
set -euo pipefail

# Parametric OpenFOAM Sweep for F1 Active Aerodynamics
# Angles: 0, 10, 20, 30 deg | Speeds: 50, 80, 90 m/s

TEMPLATE_DIR="$(cd "$(dirname "$0")" && pwd)"
CAD_DIR="$(cd "$TEMPLATE_DIR/../../cad/output" && pwd)"
RUN_ROOT="$TEMPLATE_DIR/../openfoam_runs"
mkdir -p "$RUN_ROOT"

ANGLES=("00" "10" "20" "30")
SPEEDS=(50 80 90)
WINGS=("front_wing" "rear_wing")

echo "wing,flap_angle_deg,speed_ms,Cd,Cl,L_over_D" > "$RUN_ROOT/openfoam_aero_table.csv"

for WING in "${WINGS[@]}"; do
  for ANG in "${ANGLES[@]}"; do
    for SPD in "${SPEEDS[@]}"; do
      CASE="$RUN_ROOT/${WING}_deg${ANG}_v${SPD}"
      rm -rf "$CASE"
      cp -r "$TEMPLATE_DIR" "$CASE"
      mkdir -p "$CASE/constant/triSurface"
      cp "$CAD_DIR/${WING}_3d_deg${ANG}.stl" "$CASE/constant/triSurface/wing.stl"

      # Update inlet velocity & forceCoeffs reference velocity
      sed -i "s/^Uinlet.*/Uinlet          ${SPD}.0;/" "$CASE/0/U"
      sed -i "s/magUInf.*/magUInf         ${SPD}.0;/" "$CASE/system/forceCoeffs"

      if [ "$WING" = "rear_wing" ]; then
        sed -i "s/lRef.*/lRef            0.45;/" "$CASE/system/forceCoeffs"
        sed -i "s/Aref.*/Aref            0.23625;/" "$CASE/system/forceCoeffs"
        sed -i "s/CofR.*/CofR            (0.225 0.72 0);/" "$CASE/system/forceCoeffs"
      fi

      echo "=== Running $WING | Flap ${ANG} deg | Speed ${SPD} m/s ==="
      (
        cd "$CASE"
        blockMesh > log.blockMesh
        surfaceFeatureExtract > log.surfaceFeatureExtract
        snappyHexMesh -overwrite > log.snappyHexMesh
        checkMesh > log.checkMesh
        simpleFoam > log.simpleFoam
      )

      # Extract final converged Cd and Cl from postProcessing/forceCoeffs1/0/coefficient.dat
      COEFF_FILE="$CASE/postProcessing/forceCoeffs1/0/coefficient.dat"
      if [ -f "$COEFF_FILE" ]; then
        LAST_ROW=$(tail -n 1 "$COEFF_FILE")
        CD=$(echo "$LAST_ROW" | awk '{print $2}')
        CL=$(echo "$LAST_ROW" | awk '{print $3}')
        LOD=$(awk -v cl="$CL" -v cd="$CD" 'BEGIN {printf "%.4f", cl/cd}')
        echo "${WING},${ANG},${SPD},${CD},${CL},${LOD}" >> "$RUN_ROOT/openfoam_aero_table.csv"
      fi
    done
  done
done

echo "Sweep complete. Results saved to $RUN_ROOT/openfoam_aero_table.csv"
