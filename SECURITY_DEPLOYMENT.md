# Smart Home Gate Security Deployment and Verification

## Guest passes

Open `https://smart-home.home.arpa` as `operator` and use **Guest Passes**. Choose a validity window and one entry or repeat entry. The dashboard proposes five minutes and one entry. A one-entry pass is consumed before the hub actuates the door. The door uses its usual hold time.

Editing or reactivating a pass keeps the QR unchanged. Reactivation starts a new validity window and grants one new entry when single entry is selected. Prior use stays in the audit history. Revocation is permanent. A phone screenshot works as a bearer credential until its pass becomes inactive, so give the code only to the intended guest. The hub holds 24 pass records and can reclaim revoked records. Export the audit log before routine cleanup.

## Bench provisioning

1. Confirm the installed Camera 1 firmware and flash capacity. Record the hub SoftAP MAC, face and optional plate station MACs, and the HTTPS gateway station MAC. These addresses are specific to their Wi-Fi interfaces.
2. Run `python tools/provision_gate.py --help` and generate credential and NVS inputs in a private directory outside the repository. Supply an NTP host the boards can reach. For a hub with no upstream Wi-Fi, run NTP on a fixed IP on the device subnet, such as the gateway's device-side IP. If cameras use hostnames, specify their reachable DNS server with `--device-dns`. Use `python -m esp_idf_nvs_partition_gen generate` with a partition size of `0x5000` for throwaway bench inputs. Use board-specific encrypted NVS provisioning for production. A full NVS image replacement overwrites existing state. Back up or migrate the existing NVS and face data before provisioning.
3. Put the gateway and provisioned cameras on the dedicated `SmartHome-Net` network. Keep the hub’s radio channel compatible with any upstream Wi-Fi. Connect operator devices to the gateway’s management side. Disable IP forwarding between guest/personal networks and the device subnet. Allow only the gateway, hub, and approved maintenance connections on the device side. Backend HTTP is contained on that device network. Use network equipment with Protected Management Frames and WLAN monitoring where the stock ESP32 SoftAP lacks those capabilities.
4. Point local DNS for `smart-home.home.arpa`, `camera.home.arpa`, and `plate.home.arpa` to the gateway. Set `SMARTHOME_GATEWAY_KEY`, `SMARTHOME_CAMERA_KEY`, and `SMARTHOME_PLATE_KEY` from private provisioning output. Validate and run the supplied Caddyfile. Trust the gateway’s local CA on operator devices. Keep the optional bridge key separate. Start the bridge with its key in `SMARTHOME_BRIDGE_KEY`, a trusted CA, and an explicit private directory for consented enrollment data. The camera IPs and port 81 are device-side endpoints. The gateway checks hub authorization before forwarding Camera 1 snapshots directly to the camera.
5. On spare hardware, confirm electrical egress and actuator clearance before testing. If fitted, a normally closed enclosure switch may be connected from a verified spare GPIO36 or GPIO39 to ground with an external 3.3 V pull-up. A confirmed opening suspends automated face and guest entry and triggers an alarm. The operator can clear lockdown after the enclosure is restored.

Before attaching the actuators, cold-boot the hub with the RFID reader and sensors installed. GPIO12 is both the current RFID MISO pin and the ESP32 flash-voltage strap. Check that the reader leaves it at the level required by the installed module during reset. Check sensor output voltages against the ESP32 input limits. [Espressif boot configuration](https://docs.espressif.com/projects/esptool/en/latest/esp32/advanced-topics/boot-mode-selection.html)

Flash the hub and cameras as a matched set. The current ESP-NOW protocol confirms that the hub processed the camera event. A retry of the same proof can receive a new receipt without a second door decision. If the receipt is lost, remove the phone and present it again to make another request. A receipt does not indicate that the door opened. Keep the old camera event HTTP route disabled. Camera 2 remains available as a paired device. The current vehicle gate uses RFID, as in the original hub dispatcher. Voice commands can operate lights but no longer authorize entry.

## Secure firmware and signed updates

The standard PlatformIO environments use Espressif’s prebuilt Arduino SDK for bench compilation. They cannot enable release eFuses or SDK security options. Production needs an ESP-IDF build with the compatible Arduino core and Secure Boot, flash encryption, encrypted NVS, signed-on-update verification, and rollback enabled. Confirm the chip revision supports the selected Secure Boot scheme and apply its UART/JTAG restrictions after validating recovery on spare hardware. Keep signing keys offline and independent of gate and network keys.

The 4 MB on-device face build has one app slot. The face image is approximately 2.9 MB and requires the separate `cam_face_ota_8mb` layout and a verified 8 MB device for two OTA slots. That layout relocates the face database. The hub, bridge camera, and plate builds have two slots in the 4 MB layout. Test protected face enrollment, deletion, and reload on the exact build. Camera 1 writes the existing ESP-DL format in 16-byte multiples and reports flash write failures. Back up the face database before updates. An interruption during enrollment or deletion can require restoring the database or enrolling faces again.

Use Python 3.11 and PlatformIO Core to generate and compile one Secure Boot V2 project per device role. The generator selects ESP-IDF 4.4.7 with Arduino 2.0.17 through PlatformIO Espressif32 6.9.0. Start with a new directory for each build. For example, for the hub:

```text
python tools/prepare_gate_firmware.py --role hub --out .pio/secure-hub --signing-key <private-rsa-3072-pem>
pio run -d .pio/secure-hub
python tools/package_gate_firmware.py --role hub --sdkconfig .pio/secure-hub/sdkconfig.secure --build-dir .pio/secure-hub/.pio/build/secure --esptool-dir <platformio-tool-esptoolpy-directory> --signing-key <private-rsa-3072-pem> --out .pio/signed-hub
```

Run the packaging command with PlatformIO's ESP-IDF 4.4.7 Python environment and the same PlatformIO core's `packages/tool-esptoolpy` directory. The environment is under `penv/.espidf-4.4.7` in the PlatformIO core directory. Repeat with `face-local`, `face-stream`, or `plate` as applicable. Release camera builds require working PSRAM. The packager checks the SDK flash size, partition geometry, project identity, security settings, and both signatures. The output includes a `flash-layout.json` with initial flash addresses, hashes, and the per-device NVS offsets. Publish only the signed app to each role's HTTPS OTA URL.

For initial provisioning, use the matching ESP-IDF NVS generator's `encrypt` command with a unique NVS key partition for each device. Use the NVS size and the two provisioning offsets from the release manifest. Stage both provisioning partitions with the release image on a blank device before the first normal boot. Protect the provisioning CSVs, keys, and binaries during this operation. Use a regulated supply and keep actuators disconnected. Before using release images on installed hardware, verify the silicon revision and capacity, validate OTA recovery on spare compatible hardware, and back up existing state. The first release boot permanently configures security eFuses, including disabling JTAG and UART ROM download. [ESP-IDF Secure Boot V2](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32/security/secure-boot-v2.html) [ESP-IDF NVS partition generator](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32/api-reference/storage/nvs_partition_gen.html)

When the device prerequisites are met, the operator-only `/api/security/ota` route can stage a signed update from its provisioned HTTPS URL, query status, restart into the staged update, and confirm the running image after checking device health. Configure separate image URLs for each device role. Signed images must use the matching ESP-IDF project name: `smarthome_hub`, `smarthome_face_local`, `smarthome_face_stream`, or `smarthome_plate`. The update endpoint rejects an image for a different role before it writes the inactive slot. Each board needs a route to the update host and a synchronized clock for TLS. For isolated cameras, serve OTA on the gateway's device side and provide DNS or use an IP address present in the server certificate. Use the dashboard HTTPS authentication and action header for hub requests. Use the camera gateway and its same-origin policy for camera requests. Test rejection of an untrusted release and recovery from an incomplete update before production provisioning. Leave the authenticated firmware rollback and mechanical egress paths available during maintenance.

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
