# Kinect: avatar que te imita

Proyecto en Python para la Kinect de Xbox 360: un robot 3D que copia tus
movimientos.

## Que necesitas

- Kinect de Xbox 360 con su adaptador de corriente y USB.
- Linux basado en Arch (probado en CachyOS) o Windows (sin probar).
- Una habitacion con buena luz.

## Librerias usadas y por que

| Libreria | Version probada | Por que se usa |
|---|---|---|
| **libfreenect** + **freenect** | 0.7.5 / 0.1.0 | Es el controlador libre de la Kinect: entrega la imagen y la distancia y mueve el motor. `freenect` permite usarlo desde Python. |
| **MediaPipe** | 1.0.1 | Detecta el cuerpo en la imagen (hombros, codos, rodillas...) y estima su posicion en 3D. Evita entrenar un modelo propio. |
| **Panda3D** | 1.10.16 | Motor 3D que se programa en Python: carga el robot y permite mover cada hueso. |
| **panda3d-gltf** | 1.3.0 | Convierte el modelo del robot (`.glb`) al formato de Panda3D. Solo se necesita si cambias el modelo. |
| **OpenCV** | 5.0.0.93 | Aclara la imagen cuando hay poca luz y dibuja el esqueleto en la vista de camara. |
| **NumPy** | 2.5.2 | Hace los calculos de posiciones y giros de los huesos. |

Todas son gratuitas y de codigo abierto. Probado con Python 3.14. Mas detalle
en el [reporte de compatibilidad](REPORTE_LIBRERIAS.md).

## Instalacion en Linux

Para Arch, CachyOS y derivados (el script usa `pacman`).

1. Abre una terminal en la carpeta del proyecto.
2. Ejecuta el instalador. Pide tu contrasena:

   ```bash
   bash install.sh
   ```

3. Desconecta y vuelve a conectar la Kinect.
4. Arranca el avatar:

   ```bash
   .venv/bin/python avatar.py --tilt 0
   ```

El instalador pone libfreenect, crea el entorno de Python, instala las
librerias y da permiso para usar la Kinect sin ser administrador.

## Instalacion en Windows

> **Sin probar.** Estos pasos salen de la documentacion de libfreenect y de sus
> archivos de compilacion, pero no se han ejecutado en Windows. Puede que haya
> que ajustar algo. Es bastante mas largo que en Linux porque `freenect` hay
> que compilarlo.

**1. Programas previos** (todo de 64 bits)

- [Python](https://www.python.org/downloads/) (marca *Add Python to PATH*)
- [CMake](https://cmake.org/download/)
- [Build Tools de Visual Studio](https://visualstudio.microsoft.com/downloads/)
  con la opcion *Desarrollo para el escritorio con C++*
- [libusb](https://libusb.info) 1.0.22 o posterior
- [pthreads4w](https://sourceforge.net/projects/pthreads4w/)

**2. Driver de la Kinect**

Con [Zadig](https://zadig.akeo.ie/), activa *Options > List All Devices* e
instala **libusbK** en los dispositivos *Xbox NUI Camera*, *Xbox NUI Motor* y
*Xbox NUI Audio*. No cambies el driver de otros dispositivos.

**3. Compilar libfreenect**

Descarga el [codigo de libfreenect](https://github.com/OpenKinect/libfreenect).
En la consola *x64 Native Tools Command Prompt*, dentro de esa carpeta, cambia
las rutas `C:\libusb` y `C:\pthreads` por las tuyas:

```bat
cmake -B build -A x64 -DCMAKE_INSTALL_PREFIX=C:/libfreenect ^
  -DLIBUSB_1_INCLUDE_DIR=C:/libusb/include/libusb-1.0 ^
  -DLIBUSB_1_LIBRARY=C:/libusb/lib/libusb-1.0.lib ^
  -DTHREADS_PTHREADS_INCLUDE_DIR=C:/pthreads/include ^
  -DTHREADS_PTHREADS_WIN32_LIBRARY=C:/pthreads/lib/pthreadVC3.lib ^
  -DBUILD_EXAMPLES=OFF -DBUILD_FAKENECT=OFF
cmake --build build --config Release
cmake --install build --config Release
```

**4. Entorno de Python** (en la carpeta de este proyecto)

```bat
py -m venv .venv
.venv\Scripts\activate
python -m pip install --upgrade pip
pip install -r requirements.txt cython setuptools
```

**5. Compilar `freenect`**

Descarga `freenect-0.1.0.tar.gz` desde
[PyPI](https://pypi.org/project/freenect/0.1.0/#files) y descomprimelo. Antes
de instalarlo, edita su `setup.py`:

- En el bloque de Windows (`sys.platform == "win32"`), agrega a `include_dirs`
  las rutas `r"C:\libfreenect\include\libfreenect"` y
  `r"C:\libusb\include\libusb-1.0"`.
- Mas abajo, en `Extension(...)`, cambia `runtime_library_dirs=[...]` por
  `runtime_library_dirs=[]` y `extra_compile_args=['-fPIC', '-O3']` por
  `extra_compile_args=[]`. Esas opciones son solo de Linux.

Despues instala (con el entorno activado):

```bat
pip install C:\ruta\a\freenect-0.1.0
```

**6. Copiar las DLL**

Copia `freenect.dll`, `freenect_sync.dll` (en `C:\libfreenect\lib`),
`libusb-1.0.dll` y `pthreadVC3.dll` a `.venv\Lib\site-packages`.

**7. Probar y arrancar**

```bat
python -c "import freenect; print('OK')"
python avatar.py --tilt 0
```

## Como se usa

```bash
.venv/bin/python avatar.py --tilt 0
```

En Windows: `.venv\Scripts\python avatar.py --tilt 0`

Ponte a 2 o 3 metros, de frente y con el cuerpo entero a la vista.

| Tecla | Que hace |
|---|---|
| `T` | El robot hace una pose de prueba |
| `M` | Cambia el modo espejo |
| `C` | Muestra u oculta la camara |
| `R` | Vuelve a centrar el robot |
| `Esc` | Salir |

`--tilt` inclina la Kinect (de -27 a 27) para ajustar el encuadre.

## Si algo falla

- **El robot no se mueve:** enciende la luz, alejate un poco y mira el
  recuadro de la camara.
- **No se ven las piernas:** cambia la inclinacion con `--tilt`.
- **No se detecta la Kinect:** revisa el adaptador de corriente y reconecta
  el USB.

## Mas informacion

- [Detalles tecnicos](DETALLES_TECNICOS.md)
- [Reporte de librerias y compatibilidad](REPORTE_LIBRERIAS.md)

El modelo del robot (RobotExpressive) es de dominio publico (CC0).

Los experimentos anteriores con OpenNI2 en Windows estan en la rama
[experimentos-openni2](https://github.com/Ozauri0/kinect-experiments/tree/experimentos-openni2).

## Licencia

MIT. El modelo del robot es CC0.
