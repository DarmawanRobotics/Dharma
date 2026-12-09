# Brief for DharmaController: record a tag from the app

The operator now adds the tags of a site from the app: name, marker id and size in a form, then
one press records it. The robot declares the tag in the active site's `tags.json`, waits for a
camera to see it, records its map pose and answers with the saved tag. Each site keeps its own
tags. Details:
[dharma_bridge README, Tags](../../src/dharma/system/dharma_bridge/README.md#tags) and
[Mapping and Sites, Record a tag from the app](../guide/Mapping-and-Sites.md#record-a-tag-from-the-app).

**Every tag is AprilTag `tag36h11`** (ids 0..586). The app sends no family and shows no family
picker; show `tag36h11` as a fixed label where the family is shown at all.

## When to offer it

The welcome's `commands` lists `record_tag`, `edit_tag` and `delete_tag` on a robot with this
version; hide the page without them. The list comes from the state's `tags`, which is absent
until the bridge has heard the site manager (show "Tag belum tersedia" then) and `[]` on a site
without tags.

## UI

A **Tag** page (or a section of **Sites & routes**) for the active site (state `site`):

- **The list**: the state's `tags`, already sorted by name (at most 50). Each row: `name`,
  `id`, `size` in cm (`size * 100`), a **Dock** badge when `role` is `dock`, and
  **Terekam** (surveyed, show `x`, `y` in m) or **Belum direkam** (`surveyed` false). Tags
  written by hand on the robot have their frame as name (e.g. `tag_1`); they work the same.
- **Rekam tag** opens a form:

  | Field    | Input                                  | Sent as                               |
  | -------- | -------------------------------------- | ------------------------------------- |
  | Nama     | text, 1-48 characters, trimmed         | `name` (string), unique in the site   |
  | ID       | integer 0..586                         | `id` (JSON integer: `5`, never `5.0`) |
  | Ukuran   | cm of the black square's edge, e.g. 16 | `size` in m (`0.16`), 0.01..2.0       |
  | Tag dock | checkbox (the charger's tag)           | `role`: `"dock"` or `""`              |
  | Family   | fixed text `tag36h11`                  | nothing (or `"tag36h11"`)             |

  Next to Ukuran: "ukur sisi kotak hitam, bukan kertasnya". Enable **Rekam** only with an
  active site and `localization` other than `none`; say that the robot must see the tag (at most
  4 m away, not too oblique) and stand still while it records.

- **Rekam** sends `record_tag`. Show a progress note ("Mencari tag... maks 10 detik") after
  "running", then the answer as is. On success refresh the row from the answer's `data`.
- **The same name again** (a row's **Rekam ulang**): send `record_tag` with the row's `name`,
  `id` and `size`; it surveys the tag anew. When the operator changed the id or size of an
  existing name, the robot answers
  `<name> is already tag36h11 id <id>, <size> m: replace declares it anew`: ask
  "Ganti tag ini?" and send it again with `"replace": true`. A surveyed tag in view corrects
  the robot's position, so the robot refuses to record it again (`circular: ...`) until it is
  localized from elsewhere (the dock, another tag, a pose estimate): say so with the answer.
- **Ubah** (a row): rename, change id, size or the dock role with `edit_tag`; warn that another
  id or size clears the survey ("tag harus direkam ulang"). **Hapus**: `delete_tag` after a
  confirmation.
- **Localization source**: the state's `localization` is `tag:<frame>` when localized from a
  tag; show the tag's name instead by looking the frame up in `tags` (`tag:tag36h11:5` ->
  "Tag Lobby door").

## Commands and answers

Every command answers "running" first, then one answer `{ok, msg, data}`. Show `msg` as is on
a refusal. Refusals of the argument rules:

- `name must be 1-48 characters, no line break, no space at the ends`
- `id must be a tag36h11 id: an integer 0..586`
- `size must be the black square in m: 0.01..2.0`
- `role must be '' or 'dock'`
- `family must be tag36h11: the only family`
- `replace must be true or false`, `to must be 1-48 characters, ...` (edit)

### `record_tag {name, id, size, role?, replace?}`

```json
{ "name": "Lobby door", "id": 5, "size": 0.16, "role": "" }
```

`role` left out: a new tag has none, an existing one keeps its own. `replace` defaults to
false. The answer usually comes within 15 s (10 s to find the tag, 2 s to record); wait up to
90 s after "running" like `load_site`.

- positive: `Lobby door recorded as tag36h11:5 from 18 detections (0.4 cm, 0.2 deg)` with

  ```json
  {
    "name": "Lobby door",
    "frame": "tag36h11:5",
    "id": 5,
    "family": "tag36h11",
    "size": 0.16,
    "role": "",
    "surveyed": true,
    "x": 3.214,
    "y": -1.402,
    "z": 0.903,
    "yaw": 1.571
  }
  ```

  `x`, `y`, `z` in m in the map frame, `yaw` in rad: the way the printed tag faces.

- refused before anything changes:
  `a site change is running: wait for it`,
  `tags are being recorded: wait for the recording`,
  `no site status: the site manager does not run`,
  `no active site: load a site first`,
  `not localized: localize first, a tag is saved as a map pose`,
  `id 5 is taken by Lift`,
  `Charger is the dock tag: one per site`,
  `Lobby door is already tag36h11 id 5, 0.16 m: replace declares it anew`;
- declared, but the recording failed (the tag stays in the list as **Belum direkam**; offer
  **Rekam ulang**):
  `Lobby door declared but not recorded: <why>; record_tag again to record it`, or for a tag
  surveyed before `Lobby door not recorded again, its previous pose stays: <why>`. Typical
  `<why>`:
  - `tag36h11:5 not in view closer than 4 m within 10 s`: the camera did not see it (wrong id,
    too far, too oblique, poor light, the wrong family printed);
  - `tag36h11:5: seen 3 times (needs 5)`: in view too briefly;
  - `tag36h11:5: too noisy, not saved (n=12 std=6.1cm/4.0deg)`: the robot moved or the tag is
    too small for the distance;
  - `record_tag refused: circular: map->odom comes from these tags (tag36h11:5), localize otherwise`:
    the robot is localized from this very tag; localize from another tag or the dock first;
  - `record_tag refused: not localized: ...`, `localization changed while recording, nothing saved`.

### `edit_tag {name, to?, id?, size?, role?}`

```json
{ "name": "Lobby door", "to": "Main door" }
```

Only the fields given change. A new name keeps the survey; another `id` or `size` clears it.
Positive: `Main door changed`, `Main door changed, not surveyed any more: record it again`, or
`Lobby door: nothing to change`, with the tag as `data` (`x`, `y`, `z`, `yaw` only while
`surveyed`). Refused: `no tag Lobby door`, `Main door is the name of another tag`,
`id 7 is taken by Lift`, `Charger is the dock tag: one per site`, and the busy and site
refusals above (localization is not needed).

### `delete_tag {name}`

Removes the tag and its survey. Positive: `Lobby door deleted`,
`data: {"name": "Lobby door", "frame": "tag36h11:5"}`. Refused: `no tag Lobby door`, and the
busy and site refusals.

## State

`tags: [{name, frame, id, family, size, role, surveyed, x?, y?, yaw?}]`, the active site's
tags; `x`, `y` (m, map) and `yaw` (rad) only while `surveyed`. It follows the active site: after
`load_site` the list is the new site's. After `edit_tag` and `delete_tag` it changes at once;
after `record_tag` `surveyed` turns true within 2 s (the answer's `data` has the pose at once).

## Printing the tags

- Family **tag36h11** only, the ids the site does not use yet (the list shows the used ones).
- Size: the edge of the black square, typically 0.10-0.20 m for a camera at 1-4 m; keep the
  white border around it.
- Flat, matte, at about camera height where the robot passes, facing the aisle.
