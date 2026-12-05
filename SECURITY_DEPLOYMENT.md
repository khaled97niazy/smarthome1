# Smart Home Gate Security Deployment and Verification

## Guest passes

Open `https://smart-home.home.arpa` as `operator` and use **Guest Passes**. Choose a validity window and one entry or repeat entry. The dashboard proposes five minutes and one entry. A one-entry pass is consumed before the hub actuates the door. The door uses its usual hold time.

Editing or reactivating a pass keeps the QR unchanged. Reactivation starts a new validity window and grants one new entry when single entry is selected. Prior use stays in the audit history. Revocation is permanent. A phone screenshot works as a bearer credential until its pass becomes inactive, so give the code only to the intended guest. The hub holds 24 pass records and can reclaim revoked records. Export the audit log before routine cleanup.

## Bench provisioning

1. Confirm the installed Camera 1 firmware and flash capacity. Record the hub SoftAP MAC, face and optional plate station MACs, and the HTTPS gateway station MAC. These addresses are specific to their Wi-Fi interfaces.
2. Run `python tools/provision_gate.py --help` and generate credential and NVS inputs in a private directory outside the repository. Supply a management-network NTP host the hub can reach. Use `python -m esp_idf_nvs_partition_gen generate` with a partition size of `0x5000` for throwaway bench inputs. Use board-specific encrypted NVS provisioning for production. A full NVS image replacement overwrites existing state. Back up or migrate the existing NVS and face data before provisioning.
3. Put the gateway and provisioned cameras on the dedicated `SmartHome-Net` network. Keep the hub’s radio channel compatible with any upstream Wi-Fi. Connect operator devices to the gateway’s management side. Disable IP forwarding between guest/personal networks and the device subnet. Allow only the gateway, hub, and approved maintenance connections on the device side. Backend HTTP is contained on that device network. Use network equipment with Protected Management Frames and WLAN monitoring where the stock ESP32 SoftAP lacks those capabilities.
4. Point local DNS for `smart-home.home.arpa`, `camera.home.arpa`, and `plate.home.arpa` to the gateway. Set `SMARTHOME_GATEWAY_KEY`, `SMARTHOME_CAMERA_KEY`, and `SMARTHOME_PLATE_KEY` from private provisioning output. Validate and run the supplied Caddyfile. Trust the gateway’s local CA on operator devices. Keep the optional bridge key separate. Start the bridge with its key in `SMARTHOME_BRIDGE_KEY`, a trusted CA, and an explicit private directory for consented enrollment data. The camera IPs and port 81 are device-side endpoints.
5. On spare hardware, confirm electrical egress and actuator clearance before testing. If fitted, a normally closed enclosure switch may be connected from a verified spare GPIO36 or GPIO39 to ground with an external 3.3 V pull-up. A confirmed opening suspends automated face and guest entry and triggers an alarm. The operator can clear lockdown after the enclosure is restored.

Keep the old camera event HTTP route disabled. Camera 2 remains available as a paired device. The current vehicle gate uses RFID, as in the original hub dispatcher. Voice commands can operate lights but no longer authorize entry.

## Secure firmware and signed updates

The standard PlatformIO environments use Espressif’s prebuilt Arduino SDK for bench compilation. They cannot enable release eFuses or SDK security options. Production needs an ESP-IDF build with the compatible Arduino core and Secure Boot, flash encryption, encrypted NVS, signed-on-update verification, and rollback enabled. Confirm the chip revision supports the selected Secure Boot scheme and apply its UART/JTAG restrictions after validating recovery on spare hardware. Keep signing keys offline and independent of gate and network keys.

The 4 MB on-device face build has one app slot. The face image is approximately 2.9 MB and requires the separate `cam_face_ota_8mb` layout and a verified 8 MB device for two OTA slots. That layout relocates the face database. The hub, bridge camera, and plate builds have two slots in the 4 MB layout. Test protected face enrollment and deletion on the exact build because the embedding store must support encrypted partition writes.

When the device prerequisites are met, the operator-only `/api/security/ota` route can stage a signed update from its provisioned HTTPS URL, query status, restart into the staged update, and confirm the running image after checking device health. Configure separate image URLs for each device role. Use the dashboard HTTPS authentication and action header for hub requests. Use the camera gateway and its same-origin policy for camera requests. Test rejection of an untrusted release and recovery from an incomplete update before production provisioning. Leave the authenticated firmware rollback and mechanical egress paths available during maintenance.

## 1.7 Threat model

| STRIDE category | Threat | Initial likelihood × impact | Control |
|---|---|---:|---|
| Spoofing | Unauthorized camera identity or non-live face | 3 × 3 | Pairing, encrypted ESP-NOW, HMAC challenge, head-turn check |
| Tampering | Changed authorization or reused camera proof | 3 × 3 | One-time challenges and hub-owned pass policy |
| Repudiation | Pass change or audit history disputed | 2 × 3 | Chained authenticated log and independent checkpoint |
| Information disclosure | Stream or biometric data exposed | 3 × 3 | TLS gateway, endpoint roles, network isolation, encrypted storage |
| Denial of service | Radio disruption or repeated invalid attempts | 3 × 2 | Network monitoring, throttling, safe lockdown, manual recovery |
| Elevation of privilege | Viewer or unauthenticated route operates a gate | 2 × 3 | Operator authorization on mutations, removal of anonymous unlock paths |

Scale each factor from 1 to 3. The root of the attack tree is **unauthorized entry**. Its branches are camera or credential spoofing, control or policy tampering, direct actuation through an administrative path, and physical bypass. Track each branch against its control and bench result before assigning residual scores.

## 3.7 Audit and biometric privacy

Log authorized and denied QR decisions, issuance and policy changes, known-face access, repeated unknowns, lockdown, unexpected devices, and enclosure events. A disconnect burst is an alert heuristic. It does not identify a deauthentication flood. Cameras pin the hub BSSID and authenticate it via ESP-NOW. Use the WLAN monitoring infrastructure for independent rogue-AP and management-frame visibility.

Export from the operator dashboard and run `python tools/verify_gate_audit.py --help` to verify the chain and update a checkpoint stored separately from the hub. Begin with a new chain and export before the 24-entry rolling log overtakes the last checkpoint. A missing interval is a verification failure. Restrict access to the audit key and checkpoints. System records include whether a timestamp was available. Browser time only affects the display and lighting clock.

Choose retention periods, clear enrollment permissions, and document consent and deletion for templates and any laptop enrollment photos. Do not copy example enrollment data to a deployment. Leave incident image collection off unless approved. For approved evidence, restrict and encrypt storage, retain the original digest and authenticated custody records, and reference the verified audit sequence. Use `python tools/seal_gate_evidence.py --help` on a trusted workstation to seal an approved image with AES-GCM and Ed25519 custody metadata. Keep the two evidence keys in separate protected storage. Apply the project’s documented obligations under Egypt’s Personal Data Protection Law No. 151 of 2020 and the applicable regulations.

## Evaluation

| Control | Verification | Release criterion |
|---|---|---|
| QR authorization | Host policy checks, then phone scans on the installed camera | Expiry, single and repeat entry, edits on the same QR, reactivation, revocation, and failure cases match policy |
| Camera authorization | Packet layout checks and paired-device firmware bench tests | Only an authenticated fresh decision reaches the actuator. Old HTTP camera ingress stays disabled |
| Access and video | Operator, viewer, and anonymous checks on the installed gateway | Role limits hold on dashboard, snapshots, enrollment, and stream. Direct device access is blocked from client networks |
| Biometric presentation | Compare consented ordinary and presentation samples before and after the liveness check | Report false acceptance, false rejection, and presentation acceptance separately. Set pilot targets before rollout |
| Audit and monitoring | Verify fixtures and real exports, plus station, switch, and lockdown checks | Alterations and known truncation fail verification. Authorized reset and independent egress work |
| Firmware and recovery | Validate signing, protected boot and storage, interrupted update, and rollback on spare devices | Hardware protections verified on actual production configuration. Boot and gate safety regressions pass |

The software simulator exercises actuator and sensor behavior on localhost. It does not measure radio security, physical entry, the OV2640’s scan performance, or biometric false acceptance. Record these measurements on the bench before populating the before-and-after report or declaring release readiness.

[Espressif ESP-NOW documentation](https://docs.espressif.com/projects/esp-idf/en/v4.4/esp32/api-reference/network/esp_now.html) · [Espressif flash encryption documentation](https://docs.espressif.com/projects/esp-idf/en/v4.4/esp32/security/flash-encryption.html) · [Caddy HTTPS proxy documentation](https://caddyserver.com/docs/quick-starts/https) · [Egyptian Personal Data Protection Law](https://escc.gov.eg/assets/docs/law-151-2020.pdf)
