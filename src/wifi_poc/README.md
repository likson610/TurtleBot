# Wi-Fi mapping (ROS 2 Jazzy)

Skanowanie sieci Wi-Fi na zewnętrznej karcie USB i heatmapa RSSI

Pakiety: `wifi_msgs` (wiadomości), `wifi_mapping` (węzły `wifi_scanner`, `wifi_heatmap`, launch, konfiguracja, RViz).

## 1. Konfiguracja karty (jednorazowo)
Podłącz kartę USB, a potem w katalogu `src/wifi_poc` uruchom:
```bash
chmod +x host_setup.sh
sudo ./host_setup.sh                                 # karta o domyślnym MAC f8:d1:11:1b:2f:07
sudo EXT_MAC=aa:bb:cc:dd:ee:ff ./host_setup.sh       # inna karta: podaj jej MAC (ip link)
```
Skrypt:
- wyłącza zarządzanie kartą przez NetworkManager (dopasowanie po MAC, więc główna karta Wi-Fi robota zostaje bez zmian);
- zwiększa bufory netlink, co zapobiega błędom ENOBUFS;
- instaluje `iw`, `python3-numpy` i `python3-scipy`;
- nadaje `iw` uprawnienie `cap_net_admin`, więc skan działa bez sudo;
- dodaje regułę udev, która podnosi kartę po podłączeniu.

Po aktualizacji pakietu `iw` uruchom skrypt ponownie.

Sprawdzenie:
```bash
nmcli dev            # karta zewnętrzna: unmanaged
getcap "$(readlink -f "$(command -v iw)")"   # cap_net_admin=ep
```

## 2. Budowanie
```bash
cd ~/TurtleBot
colcon build --packages-select wifi_msgs wifi_mapping
source install/setup.bash
```

## 3. Uruchomienie
```bash
ros2 launch turtlebot_mapping slam.launch.py         # terminal 1
ros2 launch wifi_mapping wifi.launch.py              # terminal 2
```
Opcje: `target_ssid:=NAZWA` (sieć na heatmapie), `rviz:=true` (podgląd), `scanner:=false` (sama heatmapa).

Skaner rusza dopiero, gdy ktoś publikuje `/map`. Gdy karty nie ma, nie skanuje,
a po podłączeniu karty sam wznawia pracę.

## 4. Podgląd w RViz2
```bash
rviz2 -d $(ros2 pkg prefix wifi_mapping)/share/wifi_mapping/rviz/wifi_heatmap.rviz
```
Warstwy można włączać i wyłączać w panelu *Displays*:
- **WiFi heatmap** — kolorowa heatmapa;
- **WiFi heatmap legend** — legenda w dBm;
- **WiFi measurements** — miejsca pomiarów.

Odznaczenie tych warstw daje samą mapę SLAM.

## 5. Zmiana sieci i zapis pomiarów
Zapisywane są pomiary wszystkich sieci, więc sieć na heatmapie można zmienić w trakcie pracy, bez ponownego przejazdu:
```bash
ros2 param set /wifi_heatmap_node target_ssid "NAZWA_SIECI"
```
Na stałe sieć ustawisz w `target_ssid` w `wifi_mapping/config/wifi_heatmap_params.yaml`. Jeśli wybranej sieci nie ma
w zasięgu, log `[TARGET]` wypisze widoczne sieci.

Wszystkie pomiary (pozycja, SSID, BSSID, kanał, RSSI) trafiają do `~/wifi_results/wifi_measurements.csv`.

Parametry heatmapy (rozdzielczość, zasięg, skala kolorów) są w `wifi_mapping/config/wifi_heatmap_params.yaml`,
a parametry skanera (kanały, okres skanu) w `wifi_mapping/config/wifi_scanner_params.yaml`.
