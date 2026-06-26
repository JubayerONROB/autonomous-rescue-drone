#!/usr/bin/env bash
# =============================================================================
# CLAUDE CODE COMMANDS
# Autonomous Rescue Drone — GitHub Repository Setup
# =============================================================================
# Run these commands in sequence in your local terminal (or paste them into
# Claude Code's CLI).  They will:
#   1. Initialise a Git repository
#   2. Create the full directory & file structure
#   3. Make an initial commit
#   4. Push to GitHub
#
# Prerequisites:
#   - Git installed and configured (git config user.name / user.email)
#   - GitHub CLI installed: https://cli.github.com/  OR  SSH key added to GitHub
#   - Replace <YOUR-GITHUB-USERNAME> below before running
# =============================================================================

REPO_NAME="autonomous-rescue-drone"
GITHUB_USER="<YOUR-GITHUB-USERNAME>"    # ← EDIT THIS

# ── Step 1: Clone / initialise ────────────────────────────────────────────────
cd ~
git init "${REPO_NAME}"
cd "${REPO_NAME}"

# ── Step 2: Create directory structure ────────────────────────────────────────
mkdir -p src/vision src/navigation src/comms config docs models tests scripts

# ── Step 3: Copy the generated files into position ───────────────────────────
# (If you downloaded the generated repo zip, unzip and move files here instead)
#
# If you are running this inside Claude Code after generating the files,
# Claude Code will have already written them to the current directory.
# Just run the git commands below.

# ── Step 4: Make all scripts executable ───────────────────────────────────────
chmod +x scripts/install.sh
chmod +x scripts/run_mission.sh

# ── Step 5: Initial Git commit ────────────────────────────────────────────────
git add .
git commit -m "feat: initial commit — Autonomous Rescue Drone project

- src/vision: YOLOv8n detector, centroid tracker, full pipeline
- src/navigation: DroneKit GPS reader, mission uploader, flight modes
- src/comms: CSV logger, UDP telemetry sender, MJPEG stream server
- config: runtime YAML config + ArduPilot parameter reference
- docs: setup guide, wiring guide, troubleshooting guide
- tests: unit tests for detector and tracker
- scripts: one-shot installer and mission launcher
- README with full architecture, hardware BOM, and AI model metrics"

# ── Step 6: Create remote repo and push ───────────────────────────────────────

# Option A: GitHub CLI (recommended — creates the repo automatically)
gh repo create "${REPO_NAME}" \
    --public \
    --description "AI-powered autonomous SAR drone for disaster response — Raspberry Pi 4B + Pixhawk + YOLOv8" \
    --push \
    --source .

# Option B: If you already created the repo on GitHub manually, use:
# git remote add origin git@github.com:${GITHUB_USER}/${REPO_NAME}.git
# git branch -M main
# git push -u origin main

echo ""
echo "✅  Repository pushed to https://github.com/${GITHUB_USER}/${REPO_NAME}"
