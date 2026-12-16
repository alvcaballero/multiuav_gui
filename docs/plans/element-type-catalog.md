# Catálogo de tipos de elemento: clave fija, tipos de fábrica y tipos del usuario

**Estado:** Propuesto — pendiente de implementar
**Fecha:** 2026-12-16
**Alcance:** `server/models/markers/elementTypes.js`, `server/controllers/markers/elementTypes.js`,
`server/schemas/database/` (ElementType), `server/schemas/zod/markers.js`, `server/common/migrations/`,
`server/data/element-types/` → `server/config/element-types/`, `client/src/settings/SettingsElementTypes*`

Antecedente: el nombre de un tipo ya se guarda normalizado (`normalizeTypeName`, `server/CLAUDE.md` › Element Type
Catalog), que nació de un tipo guardado como `"offshore-wind-turbine "`.

## 1. Problema (verificado)

- **La carpeta de assets se llama `<id>-<slug>`, y el `id` es el autoincrement de la base local.** La base
  (`data/sequelize.sqlite`) no está en git; las carpetas, en parte, sí (`git ls-files data/element-types`: `5-goliath-crane`,
  `9-power-tower`, `10-solar-panel`, `12-wind-turbine`). En otra instalación, con la base vacía, los ids salen según el
  orden en que se creen los tipos, y `12-wind-turbine/` puede quedar asignada a otro tipo. Ya hubo que renombrar carpetas
  a mano una vez (`scripts/migrateElementTypeIdToInteger.js`).
- **Las carpetas están versionadas a medias.** `13-offshore-wind-turbine/` (con su `definition.yaml`) no está en git;
  `1`–`4`, `6`–`8` y `11` tampoco. (Ya resuelto: se borraron los restos de pruebas `custom_asset_test` /
  `custom_move_test` y se sacó de git `12-wind-turbine/definition copy.yaml`.)
- **Una instalación nueva no tiene tipos**: la base arranca vacía y los assets versionados no le sirven a nadie hasta que
  alguien crea a mano un tipo con el id justo.
- `findAssetDirName` ya resuelve solo por el número; el sufijo es decorativo.

## 2. Decisiones

1. **Clave fija (`key`)**, columna nueva, `UNIQUE`, que no cambia nunca. La carpeta de un tipo es `<key>/`, sin número.
   El `id` sigue siendo la PK y lo que usan los items (`typeId`) y las URLs (`/api/markers/types/:id/...`): el cliente
   no cambia.
2. **El nombre visible es aparte y se puede cambiar** desde la interfaz. Es `UNIQUE` (normalizado), porque el sandbox
   del planner agrupa por nombre: dos tipos con el mismo nombre mezclarían sus instancias en `element_types.json`.
3. **Dos lugares, como los device models** (`server/models/deviceModels/deviceModelStore.js`):
   - **de fábrica** (`isCustom: false`): `server/config/element-types/<key>/`, versionado;
   - **del usuario** (`isCustom: true`): `server/data/element-types/<key>/`, en el `.gitignore`.
   Una clave que aparece en los dos lugares es un problema que se informa al arrancar, y gana la de fábrica.
4. **La clave de un tipo nuevo del usuario se genera** a partir del nombre (`slugify`) y, si ya existe, se le agrega
   un sufijo (`wind-turbine-2`). El usuario nunca la ve, así que no puede chocar con una carpeta reservada.
5. **Los tipos de fábrica vienen en la base.** Al arrancar se agrega cada tipo de fábrica que falte, buscado por `key`,
   leyendo su `type.yaml` (nombre, descripción, color, geometría, `parameterDefs`). **Solo se agrega, nunca se pisa**:
   si se pisara, el nombre que alguien cambió desde la interfaz volvería al original en cada reinicio. Los archivos
   (`definition.yaml`, `model.glb`, `icon.*`) se leen del disco en cada pedido, así que un cambio en ellos llega solo.
6. **Editar un tipo de fábrica desde la interfaz está permitido (opción A)**, porque hoy todo es desarrollo: escribe
   en `config/element-types/<key>/`, se ve como cambio en git y se commitea. Ver §5 para producción.
7. **Duplicar**: copia la fila y los assets a un tipo del usuario con clave nueva y pide otro nombre. Es la forma de
   crear una variante sin tocar el de fábrica.
8. **Un tipo de fábrica no se borra** (409): se volvería a agregar en el siguiente arranque.

## 3. Migración

Idempotente, al arrancar, en `common/migrations/` (antes de `sequelize.sync()`, como las demás):

1. Agregar la columna `key` y completarla: los tipos de fábrica con la clave de su carpeta de `config/`, el resto con
   `slugify(name)` (con sufijo si choca).
2. Mover cada carpeta `data/element-types/<id>-<slug>/` a `<key>/`, en `config/` si es de fábrica y en `data/` si no.
   Fuera de la transacción de la base (el sistema de archivos no tiene rollback), como hizo
   `migrateElementTypeIdToInteger.js`.
3. Escribir el `type.yaml` de cada tipo de fábrica a partir de su fila actual (una sola vez, después queda versionado).

## 4. Pasos

1. Columna `key` + unicidad de `key` y de `name` (modelo Sequelize + migración).
2. `elementTypeStore` (IO de las dos carpetas, como `deviceModelStore`) y `getAssetPath` / `ensureAssetDir` por `key`.
3. Carga de los tipos de fábrica al arrancar (insertar los que falten, nunca pisar).
4. API: `POST /api/markers/types/:id/duplicate`; `DELETE` de un tipo de fábrica → 409; crear genera la `key`.
5. Cliente (Settings › Element types): botón Duplicar; Borrar desactivado en los de fábrica.
6. Mover las carpetas actuales y decidir cuáles son de fábrica (§6).
7. Tests: unicidad, generación de clave con sufijo, carga sin pisar, borrar de fábrica = 409, duplicar, migración
   idempotente.
8. Actualizar `server/CLAUDE.md` › Element Type Catalog (hoy describe `config/planning/elementTypes.yaml` y
   `data/markerTypes.yaml`, que ya no se usan salvo en `scripts/migrateMarkersToDb.js`).

## 5. Para cuando haya producción (no ahora)

Con la opción A, un operador que edita un tipo de fábrica desde la interfaz modifica archivos versionados, y el
siguiente `git pull` de esa instalación puede chocar con su cambio o borrarlo. Al pasar a producción, agregar un
interruptor `ELEMENT_TYPES_EDIT_BUILTIN` (por defecto `true`; `false` en el `.env` de producción) que niegue la edición
de los tipos de fábrica y deje solo Duplicar. Alternativa más estricta, descartada para desarrollo porque los cambios no
llegarían al repo: escribir una copia en `data/element-types/<key>/` que tenga prioridad sobre la de fábrica.

## 6. Qué tipos son de fábrica (decidido)

**De fábrica** (`isCustom: false`, en git, vienen por defecto en la base), con su clave:

- Goliath-Crane (5) → `goliath-crane`
- Power-Tower (9) → `power-tower`
- Solar-Panel (10) → `solar-panel`
- Wind-Turbine (12) → `wind-turbine`
- offshore-wind-turbine (13) → `offshore-wind-turbine`: hoy NO está en git; entra al moverse a `config/` (paso 6).

**Del usuario** (`isCustom: true`, privados, en `data/element-types/<key>/`, fuera de git): Bridge-Crane (1),
Building-Short (2), Building-Tall (3), Crane (4), Jacket-1/2/3 (6–8), Tower-Light (11). Una instalación nueva no los
tiene; quien los use los crea o copia su carpeta de `data/`.

En el paso 6 hay que revisar qué archivos de cada carpeta de fábrica se versionan: `12-wind-turbine/model2.glb` y
`13-offshore-wind-turbine/sdf.yaml` no los usa el código (`getAssetPath` solo busca `icon.*`, `model.*` y
`definition.*`).
