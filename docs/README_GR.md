# UNO R4 WiFi → MKS Deterministic Current Runtime V3

## Ρόλοι

- **PC / GUI:** στέλνει commands, εμφανίζει και αποθηκεύει telemetry.
- **UNO R4 WiFi:** εκτελεί το standalone test profile, επιβλέπει PC/MKS communication και προωθεί το current target.
- **MKS ESP32:** εκτελεί SimpleFOC, current control, encoder/current sensing και τελικό motor enable/disable.

## Συνδέσεις

```text
PC ← USB-C → UNO R4 WiFi
UNO R4 D1/TX → level shifter → MKS GPIO23/RX
UNO R4 D0/RX ← level shifter ← MKS GPIO5/TX
GND ↔ GND
```

Στον κώδικα:

```cpp
Serial.begin(115200);   // USB-C προς PC
Serial1.begin(230400);  // D1/D0 προς MKS
```

## Αλλαγή R4 migration

Το παλιό firmware trace buffer των περίπου 114 kB αφαιρέθηκε. Τα test samples μεταδίδονται live προς το PC μέσα από μικρή bounded queue. Το GUI workflow, το MKS binary protocol, το 100 Hz command stream και τα safety watchdogs παραμένουν.

## Upload

1. Arduino IDE: επίλεξε **Arduino UNO R4 WiFi**.
2. Άνοιξε `firmware/UNOR4_WIFI_MKS_GATEWAY/UNOR4_WIFI_MKS_GATEWAY.ino`.
3. Verify και upload.
4. Το MKS firmware παραμένει στο `firmware/MKS_UART_SLAVE_STEP1/`.

## Safe defaults

- Motor disabled στο boot.
- Default effort: `0.0`.
- Enable μόνο μετά από CONFIG + INIT_FOC.
- PC timeout ή MKS link timeout οδηγεί σε STOP/DISABLE.
- Δεν υπάρχει automatic re-enable.
