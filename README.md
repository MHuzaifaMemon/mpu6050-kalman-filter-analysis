# Project III: Kalman Filter Smoothing for MPU6050 Roll and Pitch

This project processes MPU6050 sensor data and estimates roll and pitch angles using:
- Accelerometer-only estimation
- Gyroscope integration
- Complementary filter
- 2-state Kalman filter (angle + gyro bias)

It generates plots, CSV outputs, and a final report for the assignment tasks.

## What This Project Covers

The script in `gyro1.py` is built to complete the full assignment workflow:
1. Load real sensor data from CSV (with malformed-line handling)
2. Compute roll and pitch from accelerometer data
3. Integrate gyroscope angular rates
4. Compare Complementary vs Kalman filtering
5. Trace Kalman gain over time
6. Run parameter sensitivity tests (`Q_angle`, `Q_bias`, `R_meas`)
7. Evaluate slow vs rapid motion performance
8. Generate final report and output artifacts

## Project Structure

- `gyro1.py`: Main pipeline script
- `gyro2.csv`: Main raw MPU6050 dataset used by the script
- `Corsa-Install.csv`: Additional raw sensor data sample
- `Final_Report.md`: Auto-generated/updated report from the pipeline
- `Project3.pdf`: Assignment specification
- `outputs/`: Generated charts and CSV results
  - `01_raw_vs_gyro.png`
  - `02_cf_vs_kf.png`
  - `03_kalman_gain_vs_time.png`
  - `04_parameter_sensitivity.png`
  - `05_slow_vs_rapid.png`
  - `angle_estimates.csv`
  - `parameter_sweep_metrics.csv`

## Requirements

- OS: Windows (works on Linux/macOS too with equivalent commands)
- Python: 3.9+
- Libraries:
  - `numpy`
  - `matplotlib`

## Run In VS Code (Recommended)

Follow these steps exactly to avoid common path and environment errors.

### 1. Open the Correct Folder

In VS Code, open the project folder:
- `Proj3`

Do not open a parent folder or random subfolder when running commands.

### 2. Select Python Interpreter

In VS Code:
1. Press `Ctrl+Shift+P`
2. Run `Python: Select Interpreter`
3. Choose interpreter from:
   - `G:Proj3\venv\Scripts\python.exe`

### 3. Activate Virtual Environment (PowerShell)

Open a VS Code terminal (PowerShell) in the project root and run:

```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy RemoteSigned
. .\venv\Scripts\Activate.ps1
```

You should see `(venv)` at the start of your terminal prompt.

### 4. Install Dependencies (If Needed)

```powershell
pip install numpy matplotlib
```

### 5. Run the Script

```powershell
python .\gyro1.py
```

### 6. Check Outputs

After successful run:
- Charts and CSV files are in `outputs/`
- Report is in `Final_Report.md`

## Why File Paths Are Stable In This Project

`gyro1.py` uses `pathlib.Path(__file__).resolve().parent` to build paths.

That means input and output files are resolved relative to the script location, which helps prevent path bugs when launching from VS Code.

## Input Data Format

Expected CSV row format (7 numeric columns):

```text
timestamp_ms, ax, ay, az, gx, gy, gz
```

Notes:
- Non-numeric or short rows are skipped automatically.
- If all rows are invalid, the script raises an error.

## Common Errors And Fixes

### 1. `ModuleNotFoundError: No module named 'numpy'` (or `matplotlib`)

Fix:
```powershell
. .\venv\Scripts\Activate.ps1
pip install numpy matplotlib
```

### 2. `python is not recognized` or wrong Python version

Fix:
- Reselect interpreter in VS Code to `venv\Scripts\python.exe`
- Then run with:
```powershell
python .\gyro1.py
```

### 3. PowerShell script execution error when activating venv

Fix:
```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy RemoteSigned
. .\venv\Scripts\Activate.ps1
```

### 4. `FileNotFoundError` for `gyro2.csv`

Fix checklist:
- Confirm file exists at project root: `G:\Hassan Project\Proj3\gyro2.csv`
- Confirm you are running the correct script: `python .\gyro1.py`
- Confirm you opened the correct VS Code folder

### 5. Script runs but outputs look empty or report is incomplete

Fix checklist:
- Verify CSV rows are numeric and have all 7 values
- Ensure timestamps and sensor columns are valid
- Re-run the script and check terminal output summary

## Expected Success Output (Terminal)

You should see messages like:
- `Completed Project III pipeline.`
- Loaded row count summary
- List of created files under `outputs/`

## Reproducible Command Sequence (Copy/Paste)

```powershell
cd "G:\Hassan Project\Proj3"
Set-ExecutionPolicy -Scope Process -ExecutionPolicy RemoteSigned
. .\venv\Scripts\Activate.ps1
pip install numpy matplotlib
python .\gyro1.py
```

## Notes

- Running the pipeline updates `Final_Report.md`.
- Existing files in `outputs/` are overwritten with latest run results.
- If you want to test another dataset, replace `gyro2.csv` or update `INPUT_CSV` in `gyro1.py`.
