# SPDX-License-Identifier: MIT
# Runs on the board (sh -s, behind work/board/env): wpa_supplicant configurations
# for the test networks, in /run/aicfw (tmpfs). The secrets come from files copied
# next to this (work/secret/ here): g256.pw, the password of all but the enterprise
# one; e192/{ca.pem, client.pem, client.key}. Nothing of them is printed.
set -e
umask 077
d=/run/aicfw
pw=$(cat $d/g256.pw)

g256() {    # name, optional "bssid=..." line
    cat > $d/$1.conf <<EOF
ctrl_interface=$d/wpa-$1
sae_pwe=2
network={
    ssid="$SSID_G256"
    $2
    key_mgmt=SAE
    sae_password="$pw"
    pairwise=GCMP-256
    group=GCMP-256
    group_mgmt=BIP-GMAC-256
    ieee80211w=2
    $3
}
EOF
}

e192() {    # name, optional "bssid=..." line, optional extra line
    cat > $d/$1.conf <<EOF
ctrl_interface=$d/wpa-$1
network={
    ssid="$SSID_E192"
    $2
    key_mgmt=WPA-EAP-SUITE-B-192
    pairwise=GCMP-256
    group=GCMP-256
    group_mgmt=BIP-GMAC-256
    ieee80211w=2
    eap=TLS
    identity="$E192_IDENTITY"
    ca_cert="$d/e192/ca.pem"
    client_cert="$d/e192/client.pem"
    private_key="$d/e192/client.key"
    openssl_ciphers="SUITEB192"
    $3
}
EOF
}

# CCMP, as in most networks: WPA2 alone, WPA2 and WPA3 together (this
# side takes SAE), WPA3 alone. The password is the same.
ccmp() {    # name, ssid, optional "bssid=..." line, optional extra line
    case $2 in
    "$SSID_PSK") how="key_mgmt=WPA-PSK
    psk=\"$pw\"
    ieee80211w=0" ;;
    "$SSID_MIX") how="key_mgmt=SAE WPA-PSK WPA-PSK-SHA256
    psk=\"$pw\"
    ieee80211w=1" ;;
    "$SSID_SAE") how="key_mgmt=SAE
    sae_password=\"$pw\"
    ieee80211w=2" ;;
    esac
    cat > $d/$1.conf <<EOF
ctrl_interface=$d/wpa-$1
sae_pwe=2
network={
    ssid="$2"
    $3
    $how
    pairwise=CCMP
    group=CCMP
    $4
}
EOF
}

ccmp psk-5 "$SSID_PSK" "bssid=$BSS_PSK_5" ""
ccmp psk-2 "$SSID_PSK" "bssid=$BSS_PSK_2" ""
ccmp mix "$SSID_MIX" "" ""
ccmp mix-5 "$SSID_MIX" "bssid=$BSS_MIX_5" ""
ccmp mix-2 "$SSID_MIX" "bssid=$BSS_MIX_2" ""
ccmp mix-rk "$SSID_MIX" "bssid=$BSS_MIX_5" "wpa_ptk_rekey=30"
ccmp sae-5 "$SSID_SAE" "bssid=$BSS_SAE_5" ""
ccmp sae-2 "$SSID_SAE" "bssid=$BSS_SAE_2" ""
g256 g256 "" ""
g256 g256-5 "bssid=$BSS_G256_5" ""
g256 g256-2 "bssid=$BSS_G256_2" ""
g256 g256-rk "bssid=$BSS_G256_5" "wpa_ptk_rekey=30"
e192 e192 "" ""
e192 e192-5 "bssid=$BSS_E192_5" ""
e192 e192-2 "bssid=$BSS_E192_2" ""
e192 e192-rk "bssid=$BSS_E192_5" "wpa_ptk_rekey=30"
chmod 600 $d/*.conf $d/g256.pw $d/e192/*
for f in $d/*.conf; do echo "$(basename $f): $(wc -l < $f) lines, $(grep -c 'sae_password\|private_key\|psk=' $f) secret reference"; done
