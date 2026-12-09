# Warehouse demo — kézi folyosólezárás felvételi forgatókönyve

Ez a kézi mód útmutatója (`lidar:=false`). Az automatikus akadályérzékelést az [autonóm mód](autonomous-obstacles.md) dokumentálja.

A bemutató a meglévő **Gazebo Fortress + RViz + ROS 2 Humble** integrált launchot
használja. Az új `scripts/warehouse_demo_assistant.py` **nem** tervez útvonalat,
nem helyez fizikai akadályt a világba, és nem állít be automatikusan lezárást:
a meglévő pause/resume szolgáltatásokhoz kapcsolódik. A korábbi
`docs/integrated-warehouse-demo.md` dokumentáció minden fizikai és biztonsági
korlátja továbbra is érvényes.

## Előkészítés: egyetlen izolált demó

A Fedora hoston a projekt gyökeréből:

```bash
cd ~/Documents/SZE/var_e9t_warehouse
podman run --rm -it --name warehouse-demo-interactive \
  --network private --ipc private \
  -e ROS_DOMAIN_ID=171 -e ROS_LOCALHOST_ONLY=1 \
  -e IGN_PARTITION=warehouse_demo_interactive \
  -v "$PWD:/workspace:Z" localhost/var-e9t-warehouse:humble bash
```

**Első terminál, a konténerben** (itt még **ne** indíts launchot):

```bash
cd /workspace
source /opt/ros/humble/setup.bash
colcon build --packages-up-to warehouse_control
source install/setup.bash
```

**Második host terminál:** csatlakozz pontosan **ugyanabba** a konténerbe,
majd indítsd el a demósegédet *a küldetés előtt*:

```bash
podman exec -it warehouse-demo-interactive bash
source /opt/ros/humble/setup.bash
source /workspace/install/setup.bash
cd /workspace
python3 scripts/warehouse_demo_assistant.py
```

A második terminál kiírja, hogy a küldetésszolgáltatásokra vár. Ezután
**első terminál**:

```bash
ros2 launch warehouse_control warehouse_demo.launch.py \
  headless:=true rviz:=false strategy:=fifo \
  'pickup_nodes:=["r1c0","r1c0","r0c0"]'
```

A `headless:=true` kizárólag terminálos, nem képernyőn bemutatható
szimuláció. Videóhoz használd alább a GUI-változatot.

## GUI-s felvétel Fedora KDE/Xwayland alatt

Állítsd le és várd meg a headless konténer végét; egyszerre **csak egy**
demó fusson. Fedora asztali terminálban `DISPLAY`, `XAUTHORITY`
és `/tmp/.X11-unix` legyen elérhető, majd a projekt gyökeréből:

```bash
cd ~/Documents/SZE/var_e9t_warehouse
podman run --rm -it --name warehouse-demo-gui \
  --network private --ipc private --security-opt label=disable \
  --memory 4g --cpus 4 \
  -v "$PWD:/workspace" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -v "${XAUTHORITY:?Set XAUTHORITY}:/tmp/warehouse.xauth:ro" \
  -e DISPLAY -e XAUTHORITY=/tmp/warehouse.xauth \
  -e QT_QPA_PLATFORM=xcb -e QT_X11_NO_MITSHM=1 \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e ROS_DOMAIN_ID=171 -e ROS_LOCALHOST_ONLY=1 \
  -e IGN_PARTITION=warehouse_demo_gui \
  localhost/var-e9t-warehouse:humble bash
```

Ebben az első terminálban a build/source ugyanaz, mint fent. A második
host terminálban azonos parancsokkal, de `podman exec -it warehouse-demo-gui
bash` használatával **előbb** indítsd a demósegédet. Ezután az első
terminálból:

```bash
ros2 launch warehouse_control warehouse_demo.launch.py \
  headless:=false rviz:=true strategy:=fifo \
  'pickup_nodes:=["r1c0","r1c0","r0c0"]'
```

A Gazebo ablak a fizikai robotot és a polcokat, az RViz az `odom` keretbe
rajzolt **logikai tervet** mutatja. Az RViz `No tf data` figyelmeztetés a
hiányzó teljes TF-fa miatt várható; nem jelenti önmagában, hogy a
same-frame markerek hibásak.

## A videó jelenetei

1. **Indulás:** mutasd a Gazebo raktárt és az RViz tervet. A robot a
   `r0c0` depóból a `r1c0` pontra megy. Az eredeti sorrend
   `r1c0, r1c0, r0c0` (az ismétlődés szándékos).
2. **Automatikus PAUSED:** a segéd az **első** `r1c0` kiszolgálás
   teljesülésekor kéri a pause-t. A második terminál kiírja:
   `[DEMO] PAUSED: Pause request accepted.` Hagyd a robotot fizikailag
   megállni, mutasd a tervet. A szünet nem egyenlő a fizikai nyugalom
   bizonyításával.
3. **Operátori döntés:** a második terminál promptjába **kézzel** írd:
   `r0c0 r1c0`, majd Enter. Üres vagy rossz bevitelre a segéd nem
   küld lezárási kérést. Az elfogadott szolgáltatási válasz szövege
   `Resumed from r1c0; 1 closed edge(s).`
4. **Újratervezett kerülő:** az RViz a kézzel lezárt élt piros jelöléssel
   és az elfogadott alternatív tervet mutatja. Az elvárt út:
   `r1c0 → r1c1 → r1c2 → r1c3 → r1c4 → r0c4 → r0c3 →
   r0c2 → r0c1 → r0c0`. A piros jel nem Gazebo-akadály és nem
   szenzorészlelés.
5. **Befejezés:** a 2. és 3. eredeti pickup teljesül; a robot visszaér
   `r0c0` depóba, a vezérlő `REACHED` állapotra vált, a
   segéd jelzi a naplózott teljesítést. Hagyj néhány másodpercet a
   végállapotra.

**Felvételi tipp:** az RViz ablakot tedd a Gazebo mellé, a Gazebóban
nagyíts a robotra és szükség esetén csukd be az Entity Tree oldalsávot.
A korábbi tervet még a lezárás beírása előtt rögzítsd; a zöld kerülőt
közvetlenül a `RESUMED` után. Szoftveres renderelésnél a GUI a valós időnél
lassabban futhat: hosszabb haladásokat utólag megvághatsz, de ne állítsd,
hogy az RViz tervvonal a mért fizikai pálya.

A segéd a meglévő ROS `/rosout` naplófolyamát követi. Az első pickup
naplójára **300 wall másodpercig**, az elfogadott resume után a végállapotra
**900 wall másodpercig** vár. Az értékek pozitív, véges számmal külön
állíthatók: `--event-timeout 600 --finish-timeout 1800`. A szolgáltatások
elérhetőségére 90 wall másodperc, egy szolgáltatás válaszára 12 wall
másodperc a felső várakozási határ. Operátori bevitelre nincs időkorlát:
a küldetés addig PAUSED marad, amíg a kezelő nem ad meg érvényes élt és a
vezérlő el nem fogadja a folytatást.

Ha az első pickupot már lekéste, a második befejeződött, vagy a pause/resume nem fogadható el,
nem állítja, hogy sikeres volt a küldetés: **állítsd le és indíts új,
izolált világot**. Hibás resume után a vezérlő PAUSED marad. A segéd
`Ctrl+C`-je, illetve az `EOF` a bemeneten **nem** küld resume-kérést és
**nem** állítja le automatikusan a Gazebo launchot. Ha már PAUSED,
a robotot a vezérlő továbbra is megállítva tartja; ha előtte megszakítod
a segédet, a küldetés még haladhat tovább. Mindkét esetben az első
terminálban külön `Ctrl+C`-vel állítsd le a launchot, várd meg a
folyamatokat, és új videópróbát friss világban kezdj.

## Független headless igazolás

A demósegéd naplója nem fizikai validáció. A meglévő, saját szimulációt
indító validatorral (más futó launch nélkül) futtass **friss** próbát:

```bash
python3 scripts/validate_warehouse_demo.py \
  --case detour --output /tmp/warehouse-video-detour-fresh
```

A választott output könyvtárnak még nem szabad léteznie. A validátor külön
méri a pause alatti nyugalmat, az elfogadott lezárást, a waypointrendet,
a két hátralévő pickupot, a depóba visszatérést, az önálló Gazebo
világpozíciót és a végső pihenést; **headless PASS nem bizonyít GUI-t**.
Az elutasított, elérhetetlen lezáráshalmaz külön ellenőrizhető a
`--case unreachable` kapcsolóval.

A bemutató manuális *logikai* lezárást és szimulált, ideális IMU-t használ;
nem bizonyít valós akadályérzékelést, hardveres lokalizációt,
folyamatos ütközésmentességet vagy célpontosságot éles üzemben.

## Friss ellenőrzési bizonyíték — 2026-11-22

- **Headless, izolált, friss Gazebo/Fortress:** a változatlan
  `scripts/validate_warehouse_demo.py --case detour` futás **PASS**
  (`exit_code=0`, `integrated_launch=true`). A szüneteltetés alatti
  fizikai elmozdulás `0 m`, a várt 10 csomópontos kerülőút elfogadva,
  eredeti pickup ID-k `[1,2,3]`, a depó fizikai hibája `0.048915 m`,
  a végső nyugalom `5.001 s`, a parancspublisher egyetlen, a launch
  szabályosan leállt. Eredmény: `log/warehouse-demo-video-r1-20261122/`.
- **Külön friss Gazebo + RViz GUI E2E:** az új operátori segéd
  automatikus pause-ja, a tesztben beadott `r0c0 r1c0` operátori
  szöveg, a szolgáltatás által elfogadott kerülő, a 2. és 3. pickup,
  a `Final depot r0c0` és a `REACHED` mind megjelentek; a segéd
  `exit_code=0` eredménnyel zárult. Gazebo/RViz ablak-képek és
  külön launch-/operator-naplók:
  `log/warehouse-demo-video-helper-gui-20261122/`.
  A GUI-bemenetet ebben a tesztben folyamatvezérelt szöveg adta, **nem**
  élő emberi begépelés; a tényleges videóban az operátor gépeli be.
  A GUI-próba **nem** független fizikai pontossági validáció.
- **Külön elutasított lezárási próba:** friss izolált headless tesztben
  `--case unreachable` **PASS**. A `r0c0–r1c0` és `r0c0–r0c1`
  kombinációra a folytatási kérés `unreachable` választ adott; a
  küldetés PAUSED maradt, nem fogadott el új tervet és a vizsgált
  5.008 s utólagos nyugalom nulla mozgást mutatott.
  Eredmény: `log/warehouse-final-unreachable-20261122/` (nem commitolt).
- **Beadási review utáni célzott ellenőrzés:** a segéd nem véges vagy
  negatív időkorlátait elutasító, illetve `FAULT`-ra korán kilépő
  védelmeket külön, offline mock vezérlésfolyam-tesztek és egy friss,
  felépített Humble-konténeres import/argumentum/FAULT smoke teszt
  ellenőrizte (PASS). Ezek **nem** új teljes GUI- vagy Gazebo-E2E
  futások; a fenti GUI-bizonyíték a guardok előtti, funkcionálisan
  azonos pause/input/resume folyamatot igazolta.
- Mindhárom bizonyítékkönyvtár a Git által figyelmen kívül hagyott
  `log/` alatt van. Nem valós hardveres vagy akadályérzékelési próba.
