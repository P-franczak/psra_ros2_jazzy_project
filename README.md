Komendy do pobrania nowego autka:
'''
cd src/vcs_repos/roboracer_description
git fetch origin
git switch model-gym
git pull origin model-gym
'''


gz sim moving_robot.sdf

colcon build --symlink-install --packages-select roboracer_sim
source install/setup.bash
ros2 launch roboracer_sim simulation.launch.py
ros2 launch robot_camera_tools camera.launch.py

ros2 run teleop_twist_keyboard teleop_twist_keyboard

gz topic -i -t /camera (/lidar /imu)

sudo chown -R 1001:1000 ~/Documents/PSRA/psra_ros2_jazzy_project
sudo chown -R 1000:1000 ~/Documents/PSRA_nasz_projekt/psra_ros2_jazzy_project


export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH}:$HOME/ros2_ws/src/models"
echo $GZ_SIM_RESOURCE_PATH

by dodać zmienną środowiskową do basha:
echo 'export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH}:$HOME/ros2_ws/src/models"' >> ~/.bashrc
source ~/.bashrc

by uruchomic pid controller
ros2 run roboracer_sim wall_pid_controller

by uruchomic pure-pursuit
ros2 run roboracer_sim line_follower_pure_pursuit

by uruchomic pure-pursuit dynamic window
ros2 run roboracer_sim line_follower_pure_pursuit_DW

by uruchomic stanleya
ros2 run roboracer_sim line_follower_stanley
























# ROS 2 + Gazebo Harmonic docker

Repozytorium zawiera kod do wykorzystania przez studentów w celu realizacji zajęć z Percepcja i Sterowanie Robotów Autonomicznych (PiSRA) w semestrze zimowym 2026/2027.

## Wymagania

- [Docker](https://docs.docker.com/engine/install/ubuntu/)
- [Nvidia Docker](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html#container-device-interface-cdi-support)
- [VS Code devcontainer plugin](https://code.visualstudio.com/docs/devcontainers/containers#_quick-start-open-an-existing-folder-in-a-container)

> [!IMPORTANT]  
> System operacyjnym Ubuntu jest wymagany ze względu na obsługę GUI (wymaga innego podejścia przy wykorzystaniu Windowsa).

## Start

Otwórz VS Code w katalogu z projektem.
Przejdź do lewego dolnego rogu i kliknij niebieską ikonę z dwiema strzałkami skierowanymi do siebie. Z rozwijanego menu wybierz **"Open Folder in Container... ”** i poczekaj, aż docker się zbuduje. Może to potrwać do 10 minut przy wolniejszym połączeniu internetowym.

> [!TIP]
> Dla osób korzystających z Windowsa oraz WSL 2 przygotowano `Dockerfile.windows` oraz `compose.windows.yaml`. 

Po zalogowaniu się do dockera będzie on działał w sposób podobny do uruchamiania ROS na komputerze hosta. Wszystkie aplikacje GUI będą korzystać z domyślnego menedżera okien hosta, będziesz mieć również dostęp do wszystkich urządzeń na hoście, a także akceleracji GPU.
Docker ma preinstalowany [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Tutorials.html) i większość potrzebnych zależności oraz symulator [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/getstarted/).

## Dwie osoby na jednym komputerze

Każda osoba pracuje we własnym kontenerze (wspólny jest tylko obraz `psra-ros2-jazzy`, budowany raz).

1. Każda osoba klonuje repozytorium do **własnego** katalogu, np. `~/psra_ania` i `~/psra_bartek`.
2. W swoim klonie tworzy plik `.devcontainer/.env` na podstawie `.devcontainer/.env.example` (plik nie jest commitowany):

   ```bash
   cp .devcontainer/.env.example .devcontainer/.env
   ```

   i ustawia **różne** wartości:

   | Zmienna         | Osoba 1  | Osoba 2  | Do czego służy                          |
   |-----------------|----------|----------|-----------------------------------------|
   | `DEV_NAME`      | `ania`   | `bartek` | nazwa kontenera (`psra-<DEV_NAME>`)     |
   | `ROS_DOMAIN_ID` | `11`     | `22`     | izolacja topiców ROS 2                  |
   | `GZ_PARTITION`  | `ania`   | `bartek` | izolacja komunikacji Gazebo             |

3. Otwiera swój klon w VS Code i wybiera **"Reopen in Container"**.

> [!WARNING]
> Kontenery działają w sieci hosta (`network_mode: host`). Bez różnych `ROS_DOMAIN_ID` i `GZ_PARTITION` obie osoby widziałyby nawzajem swoje topici i symulacje.

Sprawdzenie w kontenerze: `echo $ROS_DOMAIN_ID $GZ_PARTITION`, a na hoście: `docker ps` (dwa kontenery `psra-<DEV_NAME>-workspace-1`).

## Pierwsze uruchomienie

Dla osób, które nie miały doczynienia ze środowiskiem ROS 2 + Gazebo, zachęcam do przerobienia tutorialu: [Gazebo Tutorial](https://gazebosim.org/docs/harmonic/tutorials/). Pozwoli to zaznajomić się z tym środowiskiem i tworzyć w przyszłości zaawansowane symulacje.

Następnie pomocne będzie odpowiednia kontrola robotami w środowisku symulacyjnym, na dobry start proszę zaznajomić się z repozytorium: [Gazebo ROS 2 Control](https://github.com/ros-controls/gz_ros2_control/).

Na sam koniec pewnym podsumowaniem, a także praktycznym podejściem do tematu jest dostarczony od [Husariona](https://husarion.com/tutorials/ros2-tutorials/1-ros2-introduction/) tutorial dla ich kilku robotów.

> [!IMPORTANT] 
Należy pamiętać, aby po zbudowaniu wywołać komendę lub pracować w nowym terminalu:
>
> ```bash
> source ~/.bashrc
> ```
>
> W tym pliku dodane są już dwie ważne ścieżki:
>
> ```bash
> /opt/ros/$ROS_DISTRO/setup.bash
> /home/developer/ros2_ws/install/setup.bash
> ```

## Przykład
1. Zbuduj obszar roboczy wraz z simple_example package.  
2. Uruchom launcha `example.launch.py`, pokazujący, w jaki sposób należy połączyć Gazebo z ROS 2, aby możliwa była wzajemna komunikacja.

## Ewaluacja regulatora

Po zbudowaniu workspace'u uruchom symulację toru:

```bash
ros2 launch roboracer_sim simulation.launch.py rviz:=false
```

W drugim terminalu uruchom ewaluację wybranego regulatora:

```bash
ros2 run roboracer_sim evaluate_controller --controller wall_pid_controller
# albo:
ros2 run roboracer_sim evaluate_controller --controller line_follower_pure_pursuit
```

Ewaluator rozpoczyna pomiar od pierwszej próbki `/odom` po uruchomieniu
regulatora, używając bieżącego położenia jako początku okrążenia. Następnie
zatrzymuje regulator po przejechaniu jednego pełnego obiegu centerline z
`models/rally_track/meshes/centerline.stl`. Wynik zawiera czas, MAE, RMSE,
95. percentyl oraz maksymalną odchyłkę od centerline. Położenie pojazdu pobiera
z symulacyjnego ground truth na `/odom`; domyślne położenie toru to
`x=0.7, y=-2.0, yaw=0°`. Można je zmienić opcjami `--track-x`, `--track-y`
i `--track-yaw`, a ścieżkę STL opcją `--track-file`.

Ewaluator obsługuje również regulator Stanley. Można wykonać kilka
kolejnych okrążeń tego samego regulatora, zapisać osobny wiersz CSV dla
każdej próby, zapisać telemetrię każdej próbki `/odom` i przekazać
parametry ROS regulatora:

```bash
ros2 run roboracer_sim evaluate_controller_trials \
  --controller line_follower_pure_pursuit \
  --trials 3 \
  --csv wyniki/pp.csv \
  --trace-csv wyniki/pp_trace.csv \
  --target-speed 0.8 \
  --controller-param speed:=0.8 \
  --controller-param curve_speed_gain:=1.0
```

Kolejne próby odbywają się na tej samej uruchomionej symulacji i zaczynają
się przy miejscu zakończenia poprzedniego okrążenia. Ewaluator nie resetuje
ani nie teleportuje robota; porównując osobne uruchomienia, należy ręcznie
uruchamiać symulację z tym samym położeniem początkowym i używać tych samych
ustawień środowiska. CSV zapisuje też pozycję i orientację startową, żeby
ułatwić kontrolę, czy próby zaczęły się w porównywalnym miejscu. Zawiera
również status, czas okrążenia, liczbę próbek oraz MAE, RMSE, P95 i
ATE RMSE, RTE RMSE dla okien 1 m, maksymalną odchyłkę od centerline, a także
średnią i szczytową prędkość
zmierzoną przez odometrię. Telemetria zawiera czas, pozycję, orientację,
prędkość, postęp na torze, pozycję referencyjną najbliższego punktu
centerline i liczbę zmian znaku błędu bocznego (diagnostyka oscylacji).
ATE porównuje pozycję robota z centerline po takim samym przebytym dystansie;
RTE porównuje względne przesunięcie robota i referencji co 1 m. Oba są
metrykami diagnostycznymi i nie zmieniają kryterium zaliczenia sweepu.

Aby znaleźć najwyższą prędkość, przy której regulator spełnia kryteria
śledzenia, wykonaj rosnący sweep prędkości. Sweep jest nastawiony na
prędkość: P95 i oscylacje są raportowane, ale nie obniżają wyniku. Poziom
przechodzi, gdy wszystkie okrążenia się zakończą i maksymalna odchyłka
bezwzględna nie przekroczy wybranego limitu:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/src/install/setup.bash
ros2 launch roboracer_sim simulation.launch.py rviz:=false
```

W osobnym terminalu uruchom sweep. Ewaluator uruchamia regulator sam:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/src/install/setup.bash
ros2 run roboracer_sim speed_sweep_controller \
  --controller line_follower_pure_pursuit_DW \
  --start-speed 0.5 \
  --max-speed 3.0 \
  --speed-step 0.25 \
  --trials 1 \
  --max-error 0.25 \
  --output-dir wyniki/speed_sweeps \
  --controller-param min_speed:=0.5 \
  --controller-param max_linear_accel:=1.5 \
  --controller-param max_linear_decel:=1.5 \
  --controller-param curve_accel_gain:=1.5 \
  --controller-param curve_speed_gain:=2.0 \
  --controller-param curve_slowdown_threshold:=0.35
```

Aktywny model `gym` ma teraz limit 3 m/s i 1,5 m/s²; domyślna prędkość
DWPP wynosi 3 m/s. Dla DWPP większe `curve_speed_gain` wyraźniej
obniża zadaną prędkość, a `curve_accel_gain` zmniejsza przyspieszenie wraz
ze wzrostem krzywizny powyżej `curve_slowdown_threshold`. Wartość `--max-error`
powyżej jest przykładowa;
należy dobrać ją do użytecznej szerokości toru, zostawiając miejsce na
szerokość pojazdu i margines od ścian. To przybliżony limit odległości od
centerline, a nie bezpośredni pomiar kontaktu ze ścianą. Sweep zatrzymuje się
przy pierwszym poziomie, który przekroczy limit lub nie ukończy wszystkich
okrążeń.
Oscylacje nie odrzucają automatycznie prędkości; są widoczne na wykresie
błędu i w liczbie zmian jego znaku. Dla regulatorów należy użyć takich
samych ustawień symulacji i punktu startowego.

Każdy sweep zapisuje `speed_sweep.csv` z wynikiem poziomów oraz osobne
pliki `trials_*.csv` i `trace_*.csv` w nowym katalogu pod
`wyniki/speed_sweeps`. Nazwa katalogu jest domyślnie znacznikiem czasu;
można ją nadpisać przez `--run-name`, ale katalog nie może już istnieć.
Najwyższą zaliczoną prędkość zadaną i średnią zmierzoną prędkość szczytową
kilku regulatorów można porównać wykresem.

```bash
ros2 run roboracer_sim plot_controller_speed_sweeps \
  --sweep "Pure Pursuit=$HOME/ros2_ws/src/wyniki/speed_sweeps/pure_pursuit/speed_sweep.csv" \
  --sweep "Stanley=$HOME/ros2_ws/src/wyniki/speed_sweeps/stanley/speed_sweep.csv" \
  --output wyniki/maksymalna_predkosc.png
```

Wykres przebiegu porównuje pozycję robota z centerline (kolor pokazuje czas),
zmierzoną prędkość względem zadanej i podpisany błąd boczny w czasie:

```bash
ros2 run roboracer_sim plot_controller_telemetry \
  --trace "Pure Pursuit @ 1.0 m/s=$HOME/ros2_ws/src/wyniki/speed_sweeps/pure_pursuit/trace_speed_1.csv" \
  --trace "Stanley @ 0.8 m/s=$HOME/ros2_ws/src/wyniki/speed_sweeps/stanley/trace_speed_0p8.csv" \
  --error-tolerance 0.10 \
  --output wyniki/przebiegi.png
```

Wyniki kilku regulatorów można porównać na jednym wykresie. Podaj każdą
ewaluację jako `etykieta=ścieżka.csv`; próby, które nie ukończyły okrążenia,
są pomijane:

```bash
ros2 run roboracer_sim plot_controller_comparison \
  --csv "Pure Pursuit=wyniki/pp.csv" \
  --csv "Stanley=wyniki/stanley.csv" \
  --output wyniki/porownanie.png
```

Wykres zapisuje czas okrążenia, MAE, RMSE, ATE RMSE, 1 m RTE RMSE i P95,
wraz ze średnią, odchyleniem standardowym i punktami dla ukończonych prób.
Dodaj `--show`, aby otworzyć wykres w oknie.


## Dodatkowe materiały
* [Getting Started](docs/getting_started.md)
* [ROS 2 Command Cheat Sheet](docs/cheatsheet.md)
* [ROS 2 Example packages in Python](docs/example.md)
* [Bridge communication between ROS and Gazebo](docs/ros_gz_bridge.md)
* [TF dla kamery i lidaru](docs/tf.md)