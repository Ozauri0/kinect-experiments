# Reporte de librerias y compatibilidad

Fecha: 2026-11-30. Proyecto: Kinect v1 (lluvia de particulas y avatar 3D).

## Resumen

| Sistema | Estado |
|---|---|
| Linux (CachyOS/Arch, x86_64) | **Probado.** Captura de la Kinect y arranque del avatar verificados. |
| Windows 10/11 (x64) | **No probado.** El codigo Python es portable y casi todo tiene paquete para Windows, pero el binding `freenect` no se instala directamente. |

No probado en ningun sistema: el avatar con una persona de cuerpo entero
frente a la camara (por parte de quien redacta), el motor (`--tilt`) y una
instalacion desde cero.

## Librerias de Python usadas directamente

| Libreria | Version probada | Para que se usa | Usada en | Licencia | Linux | Windows x64 |
|---|---|---|---|---|---|---|
| numpy | 2.5.2 | Calculo vectorial, rotaciones, particulas | app, avatar, tools | BSD-3 y otras permisivas | Wheel | Wheel |
| opencv-python | 5.0.0.93 | Imagen, ventanas, realce de la camara | app, avatar | Apache 2.0 | Wheel | Wheel |
| mediapipe | 1.0.1 | Estimacion de pose (33 puntos) | avatar | Apache 2.0 | Wheel | Wheel |
| panda3d | 1.10.16 | Render 3D y esqueleto del robot | avatar | BSD modificada | Wheel | Wheel |
| panda3d-gltf | 1.3.0 | Convertir `.glb` a `.bam` (solo preparacion) | tools | BSD-3 | Python puro | Python puro |
| freenect | 0.1.0 | Binding de Python para la Kinect | app, avatar | MIT | Se compila | **Se compila; ver abajo** |

De la biblioteca estandar: argparse, dataclasses, json, pathlib, struct, sys,
threading, time, typing.

## Dependencias indirectas

- De mediapipe: opencv-contrib-python, matplotlib, absl-py, flatbuffers,
  sounddevice, certifi.
- De panda3d-gltf: panda3d-simplepbr 0.13.1 (BSD-3), typing_extensions.

## Componentes nativos y archivos

| Componente | Version | Linux | Windows |
|---|---|---|---|
| libfreenect | 0.7.5, compilada en `/usr/local` | `install.sh` (AUR o compilacion) | Hay que compilarla (CMake + Visual Studio) |
| libusb | 1.0.30 | pacman | Necesaria para compilar y ejecutar libfreenect |
| Driver USB | - | Regla udev | libusbK con Zadig |
| RobotExpressive (modelo 3D) | - | CC0 | CC0 |
| pose_landmarker full / lite | - | Incluidos en `models/` | Incluidos en `models/` |

Version de Python probada: 3.14.9.

## Windows: que falta

1. **`pip install freenect` probablemente falle.** PyPI solo publica el codigo
   fuente (no hay wheel). Su `setup.py` busca libfreenect en
   `C:\libfreenect` o `C:\Program Files\libfreenect`, y pasa opciones propias
   de GCC (`-fPIC`, `runtime_library_dirs`) que el compilador de Microsoft no
   admite. Esto sale de leer el `setup.py`; no se ha ejecutado en Windows.
   Habria que editar ese archivo y compilar a mano.
2. **Driver:** con Zadig hay que asignar libusbK a la camara y al motor de la
   Kinect. Es incompatible con el driver del Kinect SDK de Microsoft.
3. **Scripts:** `install.sh` es solo para Arch. En Windows el entorno virtual
   usa `.venv\Scripts\python.exe` en lugar de `.venv/bin/python`.

Alternativas si se necesita Windows: usar WSL no es recomendable (requiere
reenviar el USB). Lo mas viable es compilar libfreenect y el binding, o cambiar
la captura a OpenNI2 / Kinect SDK 1.8 (la clase `KinectSource` de `avatar.py`
concentra la captura; `set_tilt` y `app.py` tambien usan freenect).

## Observaciones

- `requirements.txt` usa versiones minimas (`>=`). Una instalacion nueva puede
  traer versiones mas recientes que las probadas (por ejemplo, mediapipe 1.2.3
  u OpenCV 5.1). Para reproducir el entorno, fijar las versiones de la tabla.
- `freenect` no esta en `requirements.txt`; se instala aparte.
- Quedan instalados a la vez opencv-python y opencv-contrib-python; ambos
  proveen `cv2`. De momento funciona.

Fuente de disponibilidad de paquetes: metadatos de PyPI para las versiones
indicadas.
