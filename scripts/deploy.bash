#!/bin/bash

REMOTE_DEVICE=""
# The build produces one directory per architecture (bin-x86_64, bin-aarch64).
# Deploy sends only the one matching the target's own `uname -m` - queried locally
# for --local, over SSH otherwise - so a robot never receives binaries it can't run.
BINARY_DIRS=()
SCRIPTS_DIR="scripts"
SELECTED_BINARIES=()
LOCAL_MODE=false
# --rbh: the humanoid lives in its own tree (~/rbh_ws, launched by RBH.bash) - see scripts/RBH.bash.
RBH_MODE=false
# --firmware (deprecated): board .bin from build.bash --firmware, sent by firmware/scripts/deploy_firmware_bins.bash.
# Board firmware rides inside Motion now (rcl/FwEmbedded.h): run.bash --motion --firmware, then a plain deploy.
DEPLOY_FIRMWARE=false
FIRMWARE_OUT="build/firmware/Firmware_Build"
# 모터 부트 교체(Motion 1904)가 보는 로봇 firmware/boot 의 원본 — 내보낸 이미지 그대로(다시 빌드하면 CRC 가 released.json 과 달라 거절)
BOOT_RELEASED="firmware/RBQ_MOTOR/BOOT0_released"

print_help() {
    echo "Usage: ./deploy.bash [OPTIONS]"
    echo "  --help             Display this help message and exit."
    echo "  --pro [FILES...]    Specify binary names for selective deployment."
    echo "  --device [USER@IP] Set the remote device (default: rbq@192.168.0.10, with --rbh rbh@192.168.0.10)."
    echo "  --local            Deploy files locally on the same PC instead of remote transfer."
    echo "  --rbh              Humanoid: deploy to ~/rbh_ws instead of ~/rbq_ws. ~/RBH.bash, which"
    echo "                     rbh.service runs, is installed only when missing - it holds per-robot settings."
    echo "  --firmware         DEPRECATED - board firmware is inside Motion/Network: build with"
    echo "                     scripts/docker/run.bash --motion --firmware and deploy without this flag."
    echo "                     Still: after the files above, also send the board firmware (.bin) from $FIRMWARE_OUT"
    echo "                     (bash scripts/build.bash --firmware) to ~/rbq_ws/firmware, replacing the .bin there."
    echo "                     Remote only. The robot must already run a Motion that knows the _HW<A>_ names;"
    echo "                     firmware alone: bash firmware/scripts/deploy_firmware_bins.bash --from $FIRMWARE_OUT"
    echo "                     Also sends the released motor boot images ($BOOT_RELEASED: *.bin + released.json)"
    echo "                     as they are to ~/rbq_ws/firmware/boot for the motor boot replacement (Motion 1904)."
    echo ""
    echo "Only sends the bin-<arch>/ matching the target's uname -m (queried over SSH"
    echo "for remote deploys)."
}

exec > >(tee -a deploy.log) 2>&1

while [[ $# -gt 0 ]]; do
    case $1 in
        --help) print_help; exit 0 ;;
        --device) shift; REMOTE_DEVICE="$1"; shift ;;
        --pro) shift; while [[ $# -gt 0 && ! $1 =~ ^- ]]; do SELECTED_BINARIES+=("$1"); shift; done ;;
        --local) LOCAL_MODE=true; shift ;;
        --rbh) RBH_MODE=true; shift ;;
        --firmware) DEPLOY_FIRMWARE=true; shift ;;
        *) echo "Unknown argument: $1"; print_help; exit 1 ;;
    esac
done

if [ "$RBH_MODE" = true ]; then
    WS_NAME="rbh_ws"
    DEFAULT_DEVICE="rbh@192.168.0.10"
    SCRIPT_FILES=("RBH.bash" "start_motion.bash")
    # rbh.service runs ~/RBH.bash, the robot's own copy: it carries per-robot settings (the NIC), so a deploy
    # installs it only when missing - scripts/RBH.bash in the tree is the template for a first setup.
    HOME_LAUNCHER="RBH.bash"
    SUDO_APPS="Motion"      # Motion --rbh starts Network, Daemon and Humanoid itself
    DEFAULT_CONFIGS=()
    REMOTE_CHECK=false
else
    WS_NAME="rbq_ws"
    HOME_LAUNCHER=""
    DEFAULT_DEVICE="rbq@192.168.0.10"
    # cpu_layout.bash: body QC's CPU isolation check and fix (src/Motion/BodyQc.cpp, POST /api/qc/body/fix)
    SCRIPT_FILES=("RBQ.bash" "start_motion.bash" "start_vision.bash" "start_mediamtx.bash" "start_ros_driver.bash" "cpu_layout.bash")
    SUDO_APPS="Motion Vision"
    # Default config the app would otherwise create from its own (different) code defaults - installed only
    # when the robot has none, so a robot's tuned values are never overwritten.
    # hw_configs/leg*.ini: WalkReady's leg QC stages (cwd bin-*/ -> ../hw_configs). Missing, QC silently ran on code
    # defaults and the basic check / aging refused to start (rcl::Settings reports a missing file as loaded).
    # configs/slamnav_3d/*: what SLAMNAV_3D reads (cwd bin-*/ -> ../configs/slamnav_3d). Missing, it ran on code defaults
    # without a word (config.cpp skips a missing file) - LiDAR source, extrinsics and presets differ from the repo's.
    # obs_config.json there is ObstacleAvoid's (src/ObstacleAvoidance/main.cpp) - missing, "load failed" and code defaults.
    DEFAULT_CONFIGS=("configs/Ptz/config.ini" "hw_configs/legQC.ini" "hw_configs/legCheck.ini" "hw_configs/legAging.ini"
                     "configs/slamnav_3d/config.json" "configs/slamnav_3d/config_indoor_v2.json" "configs/slamnav_3d/config_outdoor_v2.json" "configs/slamnav_3d/mid360_config.json" "configs/slamnav_3d/preset_0.json" "configs/slamnav_3d/preset_1.json"
                     "configs/slamnav_3d/obs_config.json")
    # Remote check helper (scripts/remote/rbq-remote): support runs it as the robot user over remote check SSH - status, restarts
    # that refuse while standing. Only copied: nothing goes into the OS (Network/RemoteSsh adds a one-time key line per window).
    REMOTE_CHECK=true
fi
REMOTE_CHECK_FILES=("$SCRIPTS_DIR/remote/rbq-remote")
REMOTE_DEVICE="${REMOTE_DEVICE:-$DEFAULT_DEVICE}"
REMOTE_HOME_DIR="~/$WS_NAME"
REMOTE_SCRIPTS_DIR="$REMOTE_HOME_DIR/scripts"

# Checked before anything is sent, so a missing build does not leave a half deploy.
# Default configs: first setup only (selective deploy: only with the app that reads it). Never overwrites the robot's file.
CONFIGS_TO_DEPLOY=()
for CFG in "${DEFAULT_CONFIGS[@]}"; do
    case "$CFG" in hw_configs/*) OWNER="WalkReady" ;; configs/slamnav_3d/obs_config.json) OWNER="ObstacleAvoid" ;; configs/slamnav_3d/*) OWNER="SLAMNAV_3D" ;; *) OWNER="Ptz" ;; esac
    if [ ${#SELECTED_BINARIES[@]} -ne 0 ] && [[ " ${SELECTED_BINARIES[*]} " != *" $OWNER "* ]]; then continue; fi
    if [ -f "$CFG" ]; then
        CONFIGS_TO_DEPLOY+=("$CFG")
    else
        echo -e "\e[33mWarning: $CFG not found, skipping.\e[0m"
    fi
done

if [ "$DEPLOY_FIRMWARE" = true ]; then
    if [ "$RBH_MODE" = true ] || [ "$LOCAL_MODE" = true ]; then
        echo -e "\e[31mError: --firmware is for a remote quadruped (not with --rbh or --local).\e[0m"
        exit 1
    fi
    if ! compgen -G "$FIRMWARE_OUT/*.bin" >/dev/null; then
        echo -e "\e[31mError: no .bin in $FIRMWARE_OUT - build first: bash scripts/build.bash --firmware\e[0m"
        exit 1
    fi
fi

# Figure out the target's architecture before selecting which bin-<arch>/ to send -
# a robot never needs the other architecture's binaries. Local mode: the host IS
# the target, so `uname -m` here already answers it. Remote mode: we have to ask
# the target over SSH, so SSH setup has to happen before binary selection now
# (previously it only ran right before the transfer itself).
if [ "$LOCAL_MODE" = true ]; then
    # Get the real user's home directory (not root's if running as sudo)
    REAL_HOME="$HOME"
    if [ -n "$SUDO_USER" ]; then
        # Running as sudo, get the original user's home directory
        REAL_HOME=$(getent passwd "$SUDO_USER" | cut -d: -f6)
        if [ -z "$REAL_HOME" ]; then
            # Fallback: try to get from environment
            REAL_HOME=$(eval echo ~$SUDO_USER)
        fi
    fi

    # If still empty, use current HOME as fallback
    if [ -z "$REAL_HOME" ]; then
        REAL_HOME="$HOME"
    fi
    REAL_USER="${SUDO_USER:-$(id -un)}"

    LOCAL_HOME_DIR="$REAL_HOME/$WS_NAME"
    LOCAL_SCRIPTS_DIR="$LOCAL_HOME_DIR/scripts"
    echo "Local deployment mode: deploying to $LOCAL_HOME_DIR"

    # Create local directories if they don't exist. Binaries are NOT pre-created
    # here (no more LOCAL_BIN_DIR) - an empty bin/ would make start_*.bash take its
    # bin/ fallback and print a misleading "not found, compile it first" instead of
    # the correct "no binaries for this arch" when bin-$(uname -m) is missing.
    mkdir -p "$LOCAL_SCRIPTS_DIR"

    TARGET_ARCH="$(uname -m)"
else
    # Remote deployment - setup SSH
    echo -e "\e[33mEnter SSH password.\e[0m"
    read -s -p "SSH Password: " SSH_PASSWORD
    echo ""
    SSH_AUTH="sshpass -p $SSH_PASSWORD ssh"

    if [ ! -f "$HOME/.ssh/known_hosts" ]; then
        echo -e "\e[33mNo ~/.ssh/known_hosts yet. Now will ssh to the robot. Type the password then type exit to return\e[0m"
        ssh $REMOTE_DEVICE
    fi
    ssh-keyscan -H $(echo "$REMOTE_DEVICE" | cut -d'@' -f2) >> ~/.ssh/known_hosts 2>/dev/null

    TARGET_ARCH="$($SSH_AUTH $REMOTE_DEVICE uname -m 2>/dev/null | tr -d '\r\n')"
    if [ -z "$TARGET_ARCH" ]; then
        echo -e "\e[31mError: could not determine $REMOTE_DEVICE's architecture (ssh uname -m failed).\e[0m"
        exit 1
    fi
fi
echo "Target architecture: $TARGET_ARCH"

# A core-*.rbq package is built for one system and says which in SYSTEM (u22-x86_64, u24-aarch64, ...).
# Binaries built on another Ubuntu link other system libraries (Qt, OpenCV, ICU) and would not start,
# so refuse before copying anything. A tree without SYSTEM (a build tree, the legacy RBQ-*.zip) is not checked.
if [ -f SYSTEM ]; then
    PKG_SYSTEM="$(tr -d '\r\n' < SYSTEM)"
    OS_RELEASE='. /etc/os-release 2>/dev/null; [ "$ID" = ubuntu ] && echo "u${VERSION_ID%%.*}" || echo unknown'
    if [ "$LOCAL_MODE" = true ]; then
        TARGET_OS="$(sh -c "$OS_RELEASE")"
    else
        TARGET_OS="$($SSH_AUTH $REMOTE_DEVICE "$OS_RELEASE" 2>/dev/null | tr -d '\r\n')"
    fi
    if [ "$PKG_SYSTEM" != "$TARGET_OS-$TARGET_ARCH" ]; then
        echo -e "\e[31mError: this package is for $PKG_SYSTEM, the target is $TARGET_OS-$TARGET_ARCH - use the $TARGET_OS-$TARGET_ARCH package.\e[0m"
        exit 1
    fi
    echo "Package system: $PKG_SYSTEM (matches the target)"
fi

# A core package carries its binaries as bin-<arch>.tar.xz (core_package.bash). Unpacked here, before anything on the
# target changes: a damaged archive or a full disk stops the deploy with the old binaries still in place.
if [ -f "bin-$TARGET_ARCH.tar.xz" ]; then
    if ! command -v xz >/dev/null; then
        echo -e "\e[31mError: xz is not installed - sudo apt-get install -y xz-utils\e[0m"
        exit 1
    fi
    # Ota sized its free-space check by the smaller package file, so check the unpacked size here: the tree, plus 256 MB
    # for the copy below (rsync replaces file by file).
    UNPACKED=$(xz --robot --list "bin-$TARGET_ARCH.tar.xz" | awk '$1 == "totals" { print $5 }')
    FREE=$(df -B1 --output=avail . | tail -n 1 | tr -d ' ')
    if [ -z "$UNPACKED" ]; then
        echo -e "\e[31mError: bin-$TARGET_ARCH.tar.xz is damaged.\e[0m"
        exit 1
    fi
    if [ "$FREE" -lt $((UNPACKED + 256 * 1024 * 1024)) ]; then
        echo -e "\e[31mError: not enough disk space to unpack the binaries: $((FREE / 1024 / 1024)) MB free, $((UNPACKED / 1024 / 1024 + 256)) MB required.\e[0m"
        exit 1
    fi
    echo "Unpacking bin-$TARGET_ARCH.tar.xz ($((UNPACKED / 1024 / 1024)) MB)..."
    rm -rf .unpack && mkdir .unpack
    if ! tar --no-same-owner -xJf "bin-$TARGET_ARCH.tar.xz" -C .unpack; then
        rm -rf .unpack
        echo -e "\e[31mError: could not unpack bin-$TARGET_ARCH.tar.xz.\e[0m"
        exit 1
    fi
    # Moved into place only when complete; a second run of this tree finds bin-<arch>/ and no archive.
    chmod -R a-s .unpack
    rm -rf "bin-$TARGET_ARCH" && mv ".unpack/bin-$TARGET_ARCH" . && rmdir .unpack && rm -f "bin-$TARGET_ARCH.tar.xz" || {
        echo -e "\e[31mError: could not put bin-$TARGET_ARCH in place.\e[0m"
        exit 1
    }
fi

BINARIES_TO_DEPLOY=()
SCRIPTS_TO_DEPLOY=()

if [ ${#SELECTED_BINARIES[@]} -eq 0 ]; then
    if [ -d "bin-$TARGET_ARCH" ]; then
        BINARY_DIRS=("bin-$TARGET_ARCH")
    else
        echo -e "\e[31mError: bin-$TARGET_ARCH not found - build for the target's architecture first.\e[0m"
        exit 1
    fi
    echo "Identifying binaries in: ${BINARY_DIRS[*]}"
    IFS=$'\n' BINARIES=($(find "${BINARY_DIRS[@]}" -maxdepth 1 \( -type f -o -type l \)))
    BINARIES_TO_DEPLOY=("${BINARIES[@]}")
    # ptz_qc_engine runs its report tools from report/ next to itself. Only the .py: on the robot root's python leaves a
    # root-owned __pycache__ there, and a deploy that sends one over SSH would fail on it.
    BINARIES_TO_DEPLOY+=($(find "${BINARY_DIRS[@]}" -path '*/report/*.py'))
    # Licenses of the third-party code in bin/ - at the root of a core package or the public mirror
    # (core_package.bash, mirror_sync.bash), so the robot keeps them next to the binaries. A dev tree has it in sbom/.
    [ -f THIRD_PARTY_NOTICES.txt ] && BINARIES_TO_DEPLOY+=("THIRD_PARTY_NOTICES.txt")

    if [ ! -d "$SCRIPTS_DIR" ]; then
        echo -e "\e[31mError: scripts directory $SCRIPTS_DIR not found.\e[0m"
        exit 1
    fi
    for SCRIPT in "${SCRIPT_FILES[@]}"; do
        if [ -f "$SCRIPTS_DIR/$SCRIPT" ]; then
            SCRIPTS_TO_DEPLOY+=("$SCRIPTS_DIR/$SCRIPT")
            echo "  - Added $SCRIPT"
        else
            echo -e "\e[33mWarning: $SCRIPT not found in $SCRIPTS_DIR, skipping.\e[0m"
        fi
    done

    if [ ${#BINARIES_TO_DEPLOY[@]} -eq 0 ] && [ ${#SCRIPTS_TO_DEPLOY[@]} -eq 0 ]; then
        echo -e "\e[31mError: No files to deploy.\e[0m"
        exit 1
    fi
else
    if [ -d "bin-$TARGET_ARCH" ]; then
        BINARY_DIRS=("bin-$TARGET_ARCH")
    else
        echo -e "\e[31mError: bin-$TARGET_ARCH not found - build for the target's architecture first.\e[0m"
        exit 1
    fi
    for FILE in "${SELECTED_BINARIES[@]}"; do
        FOUND=false
        for D in "${BINARY_DIRS[@]}"; do
            if [ -f "$D/$FILE" ]; then
                BINARIES_TO_DEPLOY+=("$D/$FILE")
                FOUND=true

                # HumanFollowing의 모델은 실행 파일에 포함하고 OpenVINO 런타임은 함께 배포한다.
                # 선택 배포에서도 전체 배포와 동일한 실행 환경이 유지되도록 동반 파일을 함께 전송한다.
                if [ "$FILE" = "HumanFollowing" ] || { [ "$FILE" = "FaceDetection" ] && [ "$TARGET_ARCH" = "x86_64" ]; }; then
                    OPENVINO_RUNTIME_FOUND=false
                    OPENVINO_RUNTIME_FILES=("$D"/libopenvino*.so*)
                    for RUNTIME_FILE in "${OPENVINO_RUNTIME_FILES[@]}"; do
                        if [ -f "$RUNTIME_FILE" ]; then
                            BINARIES_TO_DEPLOY+=("$RUNTIME_FILE")
                            OPENVINO_RUNTIME_FOUND=true
                        fi
                    done
                    if [ "$OPENVINO_RUNTIME_FOUND" = false ]; then
                        echo -e "\e[31mError: OpenVINO runtime not found in $D - build HumanFollowing before deployment.\e[0m"
                        exit 1
                    fi
                fi
            fi
        done
        if [ "$FOUND" = false ]; then
            echo -e "\e[33mWarning: $FILE not found in ${BINARY_DIRS[*]}, skipping.\e[0m"
        fi
    done
    if [ ${#BINARIES_TO_DEPLOY[@]} -eq 0 ]; then
        echo -e "\e[31mError: No files to deploy.\e[0m"
        exit 1
    fi
fi

# Robot journal retention, written on every deploy (local = OTA and pc_setting/2.bash, remote below). journald keeps
# 100 files by default, and a robot powered off without shutdown leaves one unclean file per boot: a week of journal
# went (Bomi 11-09). 16 G is the cap; journald still keeps 15 % of the disk free (SystemKeepFree default). Read at the
# next boot: journald is not restarted here, the services' stdout runs through it. Why: src/rcl/LOGGING.md "Journal".
# shellcheck disable=SC2016  # expanded where it runs (here or on the robot)
JOURNALD_SETUP='
CONF=/etc/systemd/journald.conf.d/rbq.conf
WANT="# Generated by scripts/deploy.bash - robot log retention (src/rcl/LOGGING.md). Do not edit.
[Journal]
SystemMaxFiles=2000
SystemMaxUse=16G"
if [ "$(cat "$CONF" 2>/dev/null)" != "$WANT" ]; then
    # From a file, not a pipe: the remote SUDO feeds the password on stdin, so a piped tee would write nothing
    JTMP=$(mktemp) && printf "%s\n" "$WANT" > "$JTMP" && SUDO mkdir -p /etc/systemd/journald.conf.d \
        && SUDO install -o root -g root -m 0644 "$JTMP" "$CONF" \
        && echo "journald retention set in $CONF - takes effect at the next boot"
    JRC=$?
    rm -f "$JTMP"
    [ "$JRC" -eq 0 ]
fi
'

if [ "$LOCAL_MODE" = true ]; then
    # Local deployment using cp/rsync locally
    SUDO() { sudo "$@"; }
    eval "$JOURNALD_SETUP" || echo -e "\e[33mWarning: could not set journald retention.\e[0m"
    if [ ${#BINARIES_TO_DEPLOY[@]} -gt 0 ]; then
        echo "Copying binaries to $LOCAL_HOME_DIR..."
        if ! rsync -avR --progress "${BINARIES_TO_DEPLOY[@]}" "$LOCAL_HOME_DIR/"; then
            echo -e "\e[31mError: Binary copy failed.\e[0m"
            exit 1
        fi

        # NOPASSWD sudoers rules for start_motion.bash/start_vision.bash (which run
        # `sudo ./Motion` / `sudo -n ./Vision`) - without this, a fresh local deploy
        # can't start either until Network has run once to self-register the same
        # rule. This path is also what OTA runs, so it must never leave
        # /etc/sudoers in a broken state: write a dedicated drop-in, validate with
        # `visudo -cf` BEFORE installing, then swap in atomically. A distinct
        # filename (not /etc/sudoers.d/rbq) avoids fighting Network's own rule,
        # which only self-registers for the fixed robot deploy path anyway.
        SUDOERS_RULES=""
        for D in "${BINARY_DIRS[@]}"; do
            # IFS is newline-only since the BINARIES split above - split the space-separated list explicitly
            for APP in ${SUDO_APPS// /$'\n'}; do
                APP_PATH="$LOCAL_HOME_DIR/$D/$APP"
                [ -f "$APP_PATH" ] || continue
                SUDOERS_RULES+="$REAL_USER ALL=(ALL) NOPASSWD: $APP_PATH"$'\n'
            done
        done
        if [ -n "$SUDOERS_RULES" ]; then
            echo "Configuring sudoers for local start scripts..."
            # sudo ignores files whose name contains a `.` in /etc/sudoers.d/, and `visudo -cf`
            # still reports success, so a dotted username would be silently dropped: substitute it.
            SUDOERS_DROPIN="/etc/sudoers.d/rbq-${REAL_USER//./-}"
            SUDOERS_TMP="$SUDOERS_DROPIN.new"
            {
                echo "# Generated by scripts/deploy.bash --local - regenerated on every deploy. Do not edit."
                printf '%s' "$SUDOERS_RULES"
            } | sudo tee "$SUDOERS_TMP" >/dev/null
            sudo chmod 0440 "$SUDOERS_TMP"
            if sudo visudo -cf "$SUDOERS_TMP"; then
                sudo mv -f "$SUDOERS_TMP" "$SUDOERS_DROPIN"
                echo "Sudoers rules installed at $SUDOERS_DROPIN."
            else
                echo -e "\e[33mWarning: generated sudoers rules failed validation, not installed.\e[0m"
                sudo rm -f "$SUDOERS_TMP"
            fi
        fi
    fi
    if [ ${#SCRIPTS_TO_DEPLOY[@]} -gt 0 ]; then
        echo "Copying scripts to $LOCAL_SCRIPTS_DIR..."
        if ! rsync -av --progress "${SCRIPTS_TO_DEPLOY[@]}" "$LOCAL_SCRIPTS_DIR/"; then
            echo -e "\e[31mError: Script copy failed.\e[0m"
            exit 1
        fi
        if [ -n "$HOME_LAUNCHER" ] && [ -f "$LOCAL_SCRIPTS_DIR/$HOME_LAUNCHER" ]; then
            if [ -e "$REAL_HOME/$HOME_LAUNCHER" ]; then
                echo "Keeping $REAL_HOME/$HOME_LAUNCHER (per-robot, never overwritten)."
            else
                cp "$LOCAL_SCRIPTS_DIR/$HOME_LAUNCHER" "$REAL_HOME/$HOME_LAUNCHER"
                chmod +x "$REAL_HOME/$HOME_LAUNCHER"
                [ "$(id -u)" -eq 0 ] && chown "$REAL_USER": "$REAL_HOME/$HOME_LAUNCHER"
                echo "Installed $REAL_HOME/$HOME_LAUNCHER (first setup) - edit it for this robot."
            fi
        fi
        if [ "$REMOTE_CHECK" = true ] && [ -f "${REMOTE_CHECK_FILES[0]}" ]; then
            mkdir -p "$LOCAL_SCRIPTS_DIR/remote"
            cp "${REMOTE_CHECK_FILES[@]}" "$LOCAL_SCRIPTS_DIR/remote/"
            [ "$(id -u)" -eq 0 ] && chown -R "$REAL_USER": "$LOCAL_SCRIPTS_DIR/remote"
        fi
    fi
else
    # Remote deployment using rsync over SSH
    if [ ${#BINARIES_TO_DEPLOY[@]} -gt 0 ]; then
        echo "File transfer starting..."
        if ! rsync -avzR --progress --rsync-path="mkdir -p ${REMOTE_HOME_DIR[@]} && rsync" -e "$SSH_AUTH" "${BINARIES_TO_DEPLOY[@]}" "$REMOTE_DEVICE:$REMOTE_HOME_DIR/"; then
            echo -e "\e[31mError: File transfer failed.\e[0m"
            exit 1
        fi

        # NOPASSWD sudoers rules for the new bin-<arch>/ layout
        echo "Configuring sudoers on $REMOTE_DEVICE for start scripts..."
        if {
            printf '%s\n' "$SSH_PASSWORD"
            printf 'WS_NAME=%q\nSUDO_APPS=%q\n' "$WS_NAME" "$SUDO_APPS"
            cat <<'REMOTE_SUDOERS'
SUDO() { printf '%s\n' "$SUDO_PASS" | sudo -S -p '' "$@"; }
REMOTE_SUDOERS
            printf '%s\n' "$JOURNALD_SETUP"
            cat <<'REMOTE_SUDOERS'
RULES="# Generated by scripts/deploy.bash - regenerated on every deploy. Do not edit."$'\n'
FOUND=false
for APP in $SUDO_APPS; do
    APP_PATH="$HOME/$WS_NAME/bin-$(uname -m)/$APP"
    [ -f "$APP_PATH" ] || continue
    RULES+="$(id -un) ALL=(ALL) NOPASSWD: $APP_PATH"$'\n'
    FOUND=true
done
[ "$FOUND" = true ] || exit 0
# sudo ignores dotted sudoers.d names - stages .new safely; keep dots out of the filename
DROPIN="/etc/sudoers.d/rbq-$(id -un | tr . -)"
TMP=$(mktemp) || exit 1
printf '%s' "$RULES" > "$TMP" || { rm -f "$TMP"; exit 1; }
SUDO visudo -cf "$TMP" >/dev/null || { rm -f "$TMP"; exit 1; }
SUDO install -o root -g root -m 0440 "$TMP" "$DROPIN.new" || { rm -f "$TMP"; exit 1; }
rm -f "$TMP"
SUDO mv -f "$DROPIN.new" "$DROPIN"
REMOTE_SUDOERS
        # Do not unquote $SSH_AUTH: IFS is still newline-only here, so it would not word-split.
        } | sshpass -p "$SSH_PASSWORD" ssh "$REMOTE_DEVICE" 'read -rs SUDO_PASS; export SUDO_PASS; bash -s'; then
            echo "Sudoers rules installed on $REMOTE_DEVICE."
        else
            echo -e "\e[33mWarning: could not install sudoers rules on $REMOTE_DEVICE.\e[0m"
            echo -e "\e[33mIf no rule exists yet for bin-<arch>/, ${SUDO_APPS// //} cannot autostart after this deploy.\e[0m"
            echo -e "\e[33mGrant once on the robot with:\e[0m"
            echo -e "\e[33m  for APP in $SUDO_APPS; do echo \"\$USER ALL=(ALL) NOPASSWD: \$HOME/$WS_NAME/bin-\$(uname -m)/\$APP\"; done | sudo tee /etc/sudoers.d/rbq-\$USER >/dev/null && sudo chmod 0440 /etc/sudoers.d/rbq-\$USER && sudo visudo -c\e[0m"
        fi
    fi
    if [ ${#SCRIPTS_TO_DEPLOY[@]} -gt 0 ]; then
        if ! rsync -avz --progress -e "$SSH_AUTH" "${SCRIPTS_TO_DEPLOY[@]}" "$REMOTE_DEVICE:$REMOTE_SCRIPTS_DIR"; then
            echo -e "\e[31mError: Script file transfer failed.\e[0m"
            exit 1
        fi
        if [ -n "$HOME_LAUNCHER" ]; then
            sshpass -p "$SSH_PASSWORD" ssh "$REMOTE_DEVICE" \
                "if [ -e ~/$HOME_LAUNCHER ]; then echo 'Keeping ~/$HOME_LAUNCHER (per-robot, never overwritten).';
                 elif [ -f $REMOTE_SCRIPTS_DIR/$HOME_LAUNCHER ]; then cp $REMOTE_SCRIPTS_DIR/$HOME_LAUNCHER ~/ && chmod +x ~/$HOME_LAUNCHER &&
                      echo 'Installed ~/$HOME_LAUNCHER (first setup) - edit it for this robot.'; fi"
        fi
        if [ "$REMOTE_CHECK" = true ] && [ -f "${REMOTE_CHECK_FILES[0]}" ]; then
            rsync -az --rsync-path="mkdir -p $REMOTE_SCRIPTS_DIR/remote && rsync" -e "$SSH_AUTH" "${REMOTE_CHECK_FILES[@]}" "$REMOTE_DEVICE:$REMOTE_SCRIPTS_DIR/remote/" \
                || echo -e "\e[33mWarning: could not copy the remote check helper (rbq-remote) to $REMOTE_DEVICE.\e[0m"
        fi
    fi
fi

for CFG in "${CONFIGS_TO_DEPLOY[@]}"; do
    if [ "$LOCAL_MODE" = true ]; then
        # An existing file is kept silently (per-robot, never overwritten).
        if [ ! -e "$LOCAL_HOME_DIR/$CFG" ]; then
            # Only what this install creates goes to the user - dirs other apps made as root keep their owner.
            NEW_PATHS=("$LOCAL_HOME_DIR/$CFG")
            CFG_DIR="$LOCAL_HOME_DIR/$(dirname "$CFG")"
            while [ ! -d "$CFG_DIR" ]; do NEW_PATHS+=("$CFG_DIR"); CFG_DIR=$(dirname "$CFG_DIR"); done
            mkdir -p "$LOCAL_HOME_DIR/$(dirname "$CFG")"
            cp "$CFG" "$LOCAL_HOME_DIR/$CFG"
            [ "$(id -u)" -eq 0 ] && chown "$REAL_USER": "${NEW_PATHS[@]}"
            echo "Installed $LOCAL_HOME_DIR/$CFG (first setup)."
        fi
    else
        # --ignore-existing: the robot's own file stays as it is. No -a: Ptz may have created configs/Ptz as root,
        # and syncing that dir's owner/group fails the whole call (seen on a robot).
        if ! CFG_OUT=$(rsync -zR --ignore-existing --itemize-changes -e "$SSH_AUTH" "$CFG" "$REMOTE_DEVICE:$REMOTE_HOME_DIR/"); then
            echo -e "\e[33mWarning: could not send $CFG to $REMOTE_DEVICE.\e[0m"
        elif [[ "$CFG_OUT" == *"f+++"* ]]; then  # new file; an existing one is skipped silently
            echo "Installed $REMOTE_HOME_DIR/$CFG on $REMOTE_DEVICE (first setup)."
        fi
    fi
done

if [ "$DEPLOY_FIRMWARE" = true ]; then
    echo -e "\e[33mWarning: --firmware is deprecated. Board firmware is inside Motion/Network (rcl/FwEmbedded.h):\e[0m"
    echo -e "\e[33m  build with scripts/docker/run.bash --motion --firmware and deploy without --firmware.\e[0m"
    echo -e "\e[33m  A .bin copied to ~/rbq_ws/firmware beats the firmware of later Motion builds while its version is higher.\e[0m"
    # --clean: the robot's firmware/ then holds exactly this build (legacy/ and the Motion marker stay).
    # The password goes in the environment, not argv.
    echo "Deploying board firmware from $FIRMWARE_OUT..."
    if ! RBQ_DEPLOY_PASSWORD="$SSH_PASSWORD" bash firmware/scripts/deploy_firmware_bins.bash \
            --from "$FIRMWARE_OUT" --clean --device "$REMOTE_DEVICE"; then
        echo -e "\e[31mError: board firmware deploy failed - the files above were deployed, the firmware was not.\e[0m"
        echo -e "\e[33mNo .motion_fw_rules means the robot still runs an older Motion: restart it (the new Motion\e[0m"
        echo -e "\e[33mleaves the marker when it starts), then run this again.\e[0m"
        exit 1
    fi
    if [ -f "$BOOT_RELEASED/released.json" ] && compgen -G "$BOOT_RELEASED/*.bin" >/dev/null; then
        echo "Deploying motor boot images from $BOOT_RELEASED to $REMOTE_HOME_DIR/firmware/boot..."
        if ! rsync -az --rsync-path="mkdir -p $REMOTE_HOME_DIR/firmware/boot && rsync" -e "$SSH_AUTH" \
                "$BOOT_RELEASED"/*.bin "$BOOT_RELEASED/released.json" "$REMOTE_DEVICE:$REMOTE_HOME_DIR/firmware/boot/"; then
            echo -e "\e[31mError: motor boot images were not sent - the board firmware above was deployed.\e[0m"
            exit 1
        fi
    else
        echo -e "\e[33mNote: no $BOOT_RELEASED (released.json + .bin) - the robot's firmware/boot was left as is.\e[0m"
    fi
fi

echo -e "\e[32mDeployment complete.\e[0m"
