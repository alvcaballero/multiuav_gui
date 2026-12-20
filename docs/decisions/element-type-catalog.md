# Catálogo de tipos de elemento: clave fija, tipos de fábrica y tipos del usuario

**Estado:** Cerrado — implementado 2026-12-16
**Referencia de implementación:** `server/CLAUDE.md` › Element Type Catalog

Antecedente: el nombre de un tipo ya se guardaba normalizado (`normalizeTypeName`, que nació de un tipo guardado como `"offshore-wind-turbine "`).

## Problema

- La carpeta de assets se llamaba `<id>-<slug>`, donde `id` es el autoincrement local de `data/sequelize.sqlite` (no versionado), mientras parte de las carpetas sí estaban en git (`5-goliath-crane`, `9-power-tower`, `10-solar-panel`, `12-wind-turbine`). En una base nueva los IDs cambiaban según el orden de creación y las carpetas quedaban desalineadas.
- Una instalación nueva arrancaba con la base vacía y los assets versionados no servían hasta crear a mano un tipo con el `id` exacto.

## Decisiones

1. **Clave fija (`key`)**: columna nueva, `UNIQUE` e inmutable. La carpeta de assets es `<key>/`, sin número. `id` sigue siendo la PK y lo que usan `typeId` y las URLs (`/api/markers/types/:id/...`).
2. **Nombre visible separado (`name`)**: editable desde la interfaz y `UNIQUE` (normalizado), porque el sandbox del planner agrupa por nombre. Renombrar nunca renombra la carpeta.
3. **Dos lugares** (mismo patrón que `deviceModelStore.js`):
   - **de fábrica** (`isCustom: false`): `server/config/element-types/<key>/`, versionado en git;
   - **del usuario** (`isCustom: true`): `server/data/element-types/<key>/`, en `.gitignore`.
   Si una clave aparece en los dos lugares se informa al arrancar y gana la de fábrica.
4. **Generación de `key` para tipos del usuario**: `slugify(name)` con sufijo incremental (`wind-turbine-2`, ...) si colisiona con otra fila o carpeta en disco.
5. **Seed al arrancar sin pisar**: al arrancar se inserta cada tipo de fábrica que falte buscando por `key` a partir de su `type.yaml`. Nunca se sobrescriben filas existentes para respetar ediciones hechas en la interfaz.
6. **Edición de tipos de fábrica permitida en desarrollo (opción A)**: edita directamente `config/element-types/<key>/` (incluido `type.yaml`) para que el cambio se vea en git y se commitee. Se descartó escribir una copia con prioridad en `data/` durante desarrollo porque impediría que los cambios lleguen al repo. En producción no se edita: `ELEMENT_TYPES_EDIT_BUILTIN` (por defecto activo, apagado con `NODE_ENV=production`) hace que editar o subir assets a un tipo de fábrica responda `403 BUILTIN_EDIT_FORBIDDEN`; duplicar queda como la forma de cambiar uno. Es `403` y no `409` (como el borrado) porque no choca con un estado: es una política de la instalación. Detalles en `server/CLAUDE.md` › Element Type Catalog.
7. **Duplicar**: copia fila y assets (sin `type.yaml`) a un tipo del usuario con `key` nueva y nombre nuevo.
8. **Un tipo de fábrica no se borra (`409`)**: se volvería a insertar al reiniciar.

## Tipos de fábrica

- `goliath-crane` (antes `5-goliath-crane`)
- `power-tower` (antes `9-power-tower`)
- `solar-panel` (antes `10-solar-panel`)
- `wind-turbine` (antes `12-wind-turbine`; se descartó `model2.glb`, sin uso)
- `offshore-wind-turbine` (antes `13-offshore-wind-turbine`; se descartó `sdf.yaml`, sin uso)

El resto (`bridge-crane`, `building-short`, `building-tall`, `crane`, `jacket-1/2/3`, `tower-light`) quedaron como tipos del usuario (`isCustom: true`) en `server/data/element-types/<key>/`, fuera de git.
