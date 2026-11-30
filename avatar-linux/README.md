# Kinect: avatar que te imita

Proyecto en Python para la Kinect de Xbox 360. Tiene dos demos:

- **Avatar** (`avatar.py`): un robot 3D que copia tus movimientos.
- **Lluvia digital** (`app.py`): gotas que caen y rebotan sobre tu silueta.

## Que necesitas

- Kinect de Xbox 360 con su adaptador de corriente y USB.
- Linux basado en Arch (probado en CachyOS). En Windows no esta probado y
  probablemente no funcione sin cambios.
- Una habitacion con buena luz.

## Instalacion

Desde la carpeta del proyecto:

```bash
bash install.sh
```

Pide tu contrasena. Al terminar, desconecta y vuelve a conectar la Kinect.

## Como se usa

### Avatar

```bash
.venv/bin/python avatar.py --tilt 0
```

Ponte a 2 o 3 metros, de frente y con el cuerpo entero a la vista.

| Tecla | Que hace |
|---|---|
| `T` | El robot hace una pose de prueba |
| `M` | Cambia el modo espejo |
| `C` | Muestra u oculta la camara |
| `R` | Vuelve a centrar el robot |
| `Esc` | Salir |

`--tilt` inclina la Kinect (de -27 a 27) para ajustar el encuadre.

### Lluvia digital

```bash
.venv/bin/python app.py
```

| Tecla | Que hace |
|---|---|
| `+` / `-` | Aumenta o reduce la distancia que detecta |
| `R` | Reinicia la lluvia |
| `Q` o `Esc` | Salir |

## Librerias y por que se usan

| Libreria | Para que sirve aqui |
|---|---|
| **freenect** (libfreenect) | Hablar con la Kinect: recibir la imagen y la distancia, y mover el motor. |
| **MediaPipe** | Encontrar tu cuerpo en la imagen (hombros, codos, rodillas...). La Kinect por si sola no lo hace en este proyecto. |
| **Panda3D** | Dibujar el robot en 3D y mover sus articulaciones. |
| **panda3d-gltf** | Convertir el modelo del robot a un formato que Panda3D entiende. |
| **OpenCV** | Procesar la imagen (por ejemplo, aclararla si hay poca luz) y mostrar la lluvia digital. |
| **NumPy** | Hacer rapido los calculos de posiciones, giros y particulas. |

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
