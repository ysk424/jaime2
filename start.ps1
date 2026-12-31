# Launch JAIME2 v0.1 (Student Pilot)
# Examples:
#   ./start.ps1 --mock --start-delegated --duration 15
#   ./start.ps1 --stage 1 --mission straight
#   ./start.ps1 --stage 3 --image-mode adaptive --framing crop
$ErrorActionPreference = "Stop"
$python = Join-Path $PSScriptRoot ".venv\Scripts\python.exe"
if (-not (Test-Path $python)) {
    throw "Virtual environment not found: $python"
}
& $python (Join-Path $PSScriptRoot "run_jaime2.py") @args
