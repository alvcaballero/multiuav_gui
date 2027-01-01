# Contratos de la GCS

Qué entra y qué sale de la GCS, y con qué forma. Cada documento tiene dos partes separadas:

- **Hoy**: lo que hace el código. Se actualiza en el mismo commit que el código.
- **Ideal**: el contrato que tendría que existir. Es una **propuesta**: nada de esa parte está implementado salvo que
  lo diga. Cuando algo se implementa, pasa a «Hoy».

| Contrato | Quién habla con la GCS | Documento |
| --- | --- | --- |
| Telemetría | Los robots, por ROS, MQTT, MAVLink o robofleet | [robot-telemetry.md](robot-telemetry.md) |
| Planificadores | Un servicio que recibe un pedido y devuelve un plan | [planner-api.md](planner-api.md) |
| Aplicación externa | El sistema del cliente que pide misiones y recibe resultados | [external-app-api.md](external-app-api.md) |
| Altura | Todos: respecto de qué se mide | [altitude-reference.md](altitude-reference.md) |

```
                  pedido de misión                     pedido de plan
 App externa  ───────────────────────►            ───────────────────────►  Planificador
              ◄───────────────────────    GCS     ◄───────────────────────
                 eventos y resultados      │  ▲             plan
                                    misión │  │ telemetría
                                           ▼  │
                                          Robots
```

La GCS es el único punto en común: un planificador no habla con los robots y la aplicación externa no habla con el
planificador. Las tareas pendientes están en `TODO.md`, no acá.

## Reglas comunes (ideal)

Valen para los tres contratos. La columna «Hoy» dice dónde no se cumplen.

| Regla | Ideal | Hoy |
| --- | --- | --- |
| Unidades | SI: m, m/s, s. Ángulos en grados. Porcentajes de 0 a 100 | La batería va de 0 a 100 en telemetría y de 0 a 1 hacia el planificador |
| Rumbo | Grados, 0 = norte, 90 = este, sentido horario | Se cumple, pero según la fuente llega en 0..360 o en -180..180 |
| Coordenadas | Objeto con nombres: `{ "lat", "lon", "alt" }`, WGS84 | Conviven `lat`/`latitude`, `lon`/`lng`/`longitude` y arrays `[lat, lon, alt]`. A la app externa se le mandan cruzadas |
| Altura | Siempre con su referencia: `takeoff`, `amsl`, `ellipsoid`, `terrain` | Solo las tareas la declaran (`altitude_ref`). La telemetría no |
| Tiempo | ISO 8601 en UTC, tomado cuando se midió | La telemetría lleva la hora de llegada a la GCS |
| Sin dato | `null` o clave ausente. Nunca `0`, `-1` ni un valor por defecto | Se cumple en lo nuevo (`gps`, `obstacle_info`). La batería hacia el planificador no lo cumple |
| Identificadores | Texto opaco. Quien lo crea lo elige, el otro no lo interpreta | La app externa solo puede usar números |
| Errores | `{ "error": { "code", "message", "details"? } }`. El `code` es estable, el `message` es para leer | `{ "error": "texto", "code" }`, y a veces solo texto |
| Versión | En la ruta (`/v1/`). Agregar un campo opcional no la cambia; quitar o cambiar su significado, sí | No hay |
| Campos desconocidos | El que recibe los ignora y no falla | Depende del endpoint |
| Esquema | Un JSON Schema por mensaje, validado en los dos lados y en los tests | Hay esquemas zod para la misión y los dispositivos, no para estos contratos |
