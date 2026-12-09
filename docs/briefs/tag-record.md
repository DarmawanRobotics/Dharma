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
version; hide the page without them.

The list comes from the state's `tags`. **Not every state carries it**: the robot sends `tags`
when the list changes (in 3 states in a row) and once a second, not in all 10 states a second.
Keep the last `tags` of the session and replace it whenever a state carries `tags`; a state
without `tags` leaves the list as it was. Until the first one arrives (about 1 s after the
session opens; never while the robot has not heard the site manager), show "Tag belum
tersedia". `[]` is a site without tags. Forget the list when the session ends.

## UI

A **Tag** page (or a section of **Sites & routes**) for the active site (state `site`):

- **The list**: the last `tags`, already sorted by name (at most 50). Each row: `name`, `id`,
  `size` in cm (`size * 100`), a **Dock** badge when `role` is `dock`, and **Terekam**
  (surveyed, show `x`, `y` in m) or **Belum direkam** (`surveyed` false). Tags written by hand
  on the robot have their frame as name (e.g. `tag_1`); they work the same. An entry from an
  older file with only a pose has `id` -1, `family` `""` and `size` 0: show "-" for id and size;
  recording a tag with the id in its frame (`tag36h11:7` -> id 7) declares it and keeps its pose
  (open **Rekam tag** with the row's name and that id). **Ubah** may rename it or set the dock
  role; another id or size is refused with
  `<name> holds a pose without declaration: record_tag with its id and size declares it`.
- **Rekam tag** opens a form:

  | Field    | Input                                  | Sent as                               |
  | -------- | -------------------------------------- | ------------------------------------- |
  | Nama     | text, 1-48 characters, trimmed         | `name` (string), unique in the site   |
  | ID       | integer 0..586                         | `id` (JSON integer: `5`, never `5.0`) |
  | Ukuran   | cm of the black square's edge, e.g. 16 | `size` in m (`0.16`), 0.01..2.0       |
  | Tag dock | checkbox (the charger's tag)           | `role`: `"dock"` or `""`              |
  | Family   | fixed text `tag36h11`                  | nothing (or `"tag36h11"`)             |

  Next to Ukuran: "ukur sisi kotak hitam, bukan kertasnya". A name may not look like a frame
  (`tag36h11:9`). Enable **Rekam** only with an active site and `localization` other than
  `none`; while localization is uncertain the robot refuses with
  `localization is uncertain: localize again, a tag is saved as a map pose` (the state's
  `localization` still shows the source then): show it as is. Say that the robot must see the
  tag (at most 4 m away, not too oblique) and stand still while it records.

- **Rekam** sends `record_tag`. Show a progress note ("Mencari tag... maks 10 detik") after
  "running", then the answer as is. On success refresh the row from the answer's `data`.
- **Another id or size for an existing name** (the form): the robot answers
  `<name> is already tag36h11 id <id>, <size> m: replace declares it anew`. Ask
  "Ganti tag ini?" and send it again with `"replace": true`.
- **Rekam ulang** (a row): send `record_tag` with the row's `name`, `id`, `size` and
  `"replace": true`. For a surveyed row ask first: "Posisi lama dihapus, lalu tag direkam
  ulang?". `replace` clears the tag's old pose before it records, so the tag no longer corrects
  the robot's position. A surveyed tag in view corrects the robot's position, so a tag the
  robot is localized from cannot be recorded until the robot is localized again without it.
  The robot then answers
  `<name> declared but not recorded: the robot is localized from this tag; localize again (the dock, another tag or a pose estimate), then record it`:
  show it; once the operator has localized the robot again (dock, another tag, Pose Estimate),
  **Rekam ulang** records it. Without `replace` a surveyed tag keeps its old pose when the
  recording fails, and the answer for the same case says so:
  `<name> not recorded again, its previous pose stays: the robot is localized from this tag; record_tag with replace true clears its pose, then localize again (the dock, another tag or a pose estimate) and record it`.
- **Ubah** (a row): rename, change id, size or the dock role with `edit_tag`; warn that another
  id or size clears the survey ("tag harus direkam ulang"). **Hapus**: `delete_tag` after a
  confirmation.
- **Localization source**: the state's `localization` is `tag:<frame>` when localized from a
  tag; show the tag's name instead by looking the frame up in `tags` (`tag:tag36h11:5` ->
  "Tag Lobby door").
- **Tags in view** (owner 2026-12-09: "label nama tagnya aja, gausah id-nya"): while the
  state carries `tags_seen` (the names of the tags the camera sees now, e.g. `["Test"]`), show
  them labelled with the name only: never an id, frame or family. On the map, highlight each
  surveyed tag of those names (its `x`, `y` from `tags`) with its name beside it; on the drive
  screen a chip "Tag: Test". Without the field no tag is in view. Everywhere a tag is drawn on
  the map (surveyed tags), label it with its `name` only as well.
- **Localize from a tag** (owner 2026-12-09: "kalau diklik aja lokalisasi by tag baru jalan,
  bukan terus-terusan"): a button **Lokalisasi tag** sends `localize` (no args): the robot
  localizes once from the most precise known tag in view and answers ok, or refuses with the
  reason (e.g. `no usable tag: none of [...] in view`): show it as is. Offer it while
  `tags_seen` is not empty.
- **Tag localization mode** (Settings): **Manual** (the S10's default) or **Auto**, sent as
  `tag_localization {"mode": "manual"}` / `{"mode": "auto"}`. Manual: tags localize the robot
  only on the button. Auto: any tag in view localizes and corrects the robot by itself. Read the
  mode when the settings open with `tag_localization {}` (answer `data.mode`: `auto`, `manual`
  or `mixed`); the robot keeps it across restarts.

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
false; true declares the tag anew without its old pose (another id or size, or the same). The
answer usually comes within 15 s (10 s to find the tag, 2 s to record); wait up to 90 s after
"running" like `load_site`.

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
    "yaw": 1.571,
    "site": "lobby"
  }
  ```

  `x`, `y`, `z` in m in the map frame, `yaw` in rad: the way the printed tag faces. `site` is
  the site the tag was saved in (the state's `site`).

- refused before anything changes:
  `a site change is running: wait for it`,
  `tags are being recorded: wait for the recording`,
  `no site status: the site manager does not run`,
  `no active site: load a site first`,
  `not localized: localize first, a tag is saved as a map pose`,
  `localization is uncertain: localize again, a tag is saved as a map pose`,
  `the site has 50 tags, the most the app lists: delete one first` (a new name),
  `id 5 is taken by Lift`,
  `Charger is the dock tag: one per site`,
  `Lobby door is already tag36h11 id 5, 0.16 m: replace declares it anew`,
  `Pintu holds a pose without declaration under tag36h11:7: replace declares it anew` (a row
  with id -1 and another id: `replace` declares it under the new id without the old pose),
  `tag36h11:9 is the frame of tag36h11 id 9: choose another name`,
  `tag_1 is the frame of Lift: choose another name`;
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
  - `tag36h11:5 not saved: deleted or changed in the tags file meanwhile`: someone changed the
    tag on the robot while it recorded;
  - `record_tag refused: not localized: ...`, `localization changed while recording, nothing saved`.
- the robot is localized from this very tag: the two answers under **Rekam ulang** above.

### `edit_tag {name, to?, id?, size?, role?}`

```json
{ "name": "Lobby door", "to": "Main door" }
```

Only the fields given change. A new name keeps the survey; another `id` or `size` clears it.
Positive: `Main door changed`, `Main door changed, not surveyed any more: record it again`, or
`Lobby door: nothing to change`, with the tag and `site` as `data` (`x`, `y`, `z`, `yaw` only
while `surveyed`). Refused: `no tag Lobby door`, `Main door is the name of another tag`,
`id 7 is taken by Lift`, `Charger is the dock tag: one per site`,
`tag36h11:7 holds a pose without declaration: delete it first`,
`tag36h11:7 holds a pose without declaration: record_tag with its id and size declares it` (an
`id` or `size` for a row with id -1), the name rules of `record_tag`, and the busy and site
refusals above (localization is not needed).

### `delete_tag {name}`

Removes the tag and its survey. Positive: `Lobby door deleted`,
`data: {"name": "Lobby door", "frame": "tag36h11:5", "site": "lobby"}`. Refused:
`no tag Lobby door`, and the busy and site refusals.

## State

`tags: [{name, frame, id, family, size, role, surveyed, x?, y?, yaw?}]`, the active site's
tags; `x`, `y` (m, map) and `yaw` (rad) only while `surveyed`:

```json
{
  "tags": [
    {
      "name": "Charger",
      "frame": "tag36h11:2",
      "id": 2,
      "family": "tag36h11",
      "size": 0.16,
      "role": "dock",
      "surveyed": true,
      "x": -9.6,
      "y": 0.0,
      "yaw": 0.0
    },
    {
      "name": "Lobby door",
      "frame": "tag36h11:5",
      "id": 5,
      "family": "tag36h11",
      "size": 0.16,
      "role": "",
      "surveyed": false
    }
  ]
}
```

`tags_seen: ["<name>", ...]`, in every state (10 a second) while the camera sees declared tags
(a detection at most 1 s old): their names, as in `tags`, sorted. Absent when no tag is in view.

`tags` comes with a state on a change and once a second (see "When to offer it"). It follows the
active site: after `load_site` the list is the new site's. After `edit_tag` and `delete_tag` it
changes at once; after `record_tag` `surveyed` turns true within 2 s (the answer's `data` has
the pose at once).

## Printing the tags

- Family **tag36h11** only, the ids the site does not use yet (the list shows the used ones).
- Size: the edge of the black square, typically 0.10-0.20 m for a camera at 1-4 m; keep the
  white border around it.
- Flat, matte, at about camera height where the robot passes, facing the aisle.
