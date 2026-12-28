# Venues: the field as measured

A venue is a field as it was measured: the official AprilTag layout corrected where the tags were
found, such as WPIcal's output for an event's field. Fields aren't built exactly to the drawings, and tags on a practice
field are printed on paper and hung on plywood. A robot that knows where the tags really are
localizes better.

Venues are data, never code. Nothing about one needs a rebuild or a deploy at an event.

## The file

A venue file is a small JSON document that embeds WPILib's layout unchanged (`VenueFile` reads it):

```json
{
  "format": 2,
  "name": "Practice field, October",
  "kind": "practice",
  "base": "2026 FRC Rebuilt Welded",
  "layout": { "...": "WPILib's layout, as WPILib or WPIcal writes it" },
  "moved": {"14": "the panel was rehung after the survey"},
  "method": "hand",
  "date": "2026-10-12",
  "cameras": {
    "types": {"ThriftyCam": {"exposureMs": 1.5, "gain": 40}},
    "stations": {"back": {"type": "ThriftyCam", "gain": 52}}
  }
}
```

| Key | What |
|---|---|
| `kind` | `practice`, `shop` ([below](#a-shops-tags)), `event`, or `official` |
| `base` | The official layout the survey was measured against |
| `layout` | Either of WPILib's formats: the field format (`field-tags`) or the earlier AprilTag layout (`tags`, which WPIcal and PhotonVision use) |
| `moved` | Optional. Why a tag sits more than 10 cm or 5° from its official place |
| `method`, `date` | Optional. How and when it was measured: `official` for the official layout as it is |
| `cameras` | Optional. Its cameras' exposure and gain ([below](#camera-settings)) |

A key the format doesn't have is an error, so a misspelling can't pass silently.

Tags are in WPILib's field frame: meters from the field's center, x toward the blue alliance wall
and y to the red drivers' left. Format 1 measured from a corner of the field, as WPILib did until
2026, and the robot refuses it by that name. A bare layout doesn't say which it is. One measured
from the corner puts every tag meters from its official place, which the upload lists.

**A bare WPILib layout uploads too,** such as WPIcal's output. The robot wraps it as an event
venue, with method "unknown", and says so.

## A shop's tags

A shop rarely has room for a field, or a wall where each tag officially goes. A `shop` venue hangs
some of the game's tags wherever they fit. The upload checks it less: its tags aren't judged
against their official places, and their partners aren't checked. The robot still pairs tags by
their official places, so places on the field still come out. It still needs the base's tags, its
field size, and every tag inside the field's walls. Like a practice field's, it's never used with
the field attached.

1. **Pick the tags to hang**, four to eight, from the game's layout, by number. Print each at the
   game's size, the black square's edge measured to the millimeter, flat on something rigid. The
   robot solves images at the size the season's field gives its tags (6.5 in for Rebuilt), whatever
   the venue says: a venue moves tags, never resizes them.
2. **Lay the shop out in the field's coordinates.** Mark the middle of the shop's floor as
   the origin, as the field's center is the field's, with x along one wall and y a quarter turn to
   its left. The shop has to fit inside the field's length and width, since the robot refuses an
   image that puts it off the field. A shop bigger than the field uses the part that fits.
3. **Hang each tag** flat, level, and square to the wall it's on. Measure its center: x and y from
   the origin, negative on its far sides, and z, its height above the floor, each twice to 5 mm. Note which way its
   face points.
4. **Write the venue.** Copy the game's layout, the file the base names. It's in WPILib's fields
   library, such as `org/wpilib/fields/frc/2026-rebuilt-welded.json`. Wrap it in a venue file with
   `"kind": "shop"`, `"method": "hand"` and the date. Then change each hung tag's `translation` to
   what you measured, and its `quaternion` to the way its face points:

   | Face points | W | X | Y | Z |
   |---|---|---|---|---|
   | Along +x | 1 | 0 | 0 | 0 |
   | Along +y | 0.7071068 | 0 | 0 | 0.7071068 |
   | Along -x | 0 | 0 | 0 | 1 |
   | Along -y | 0.7071068 | 0 | 0 | -0.7071068 |

   Leave the tags you didn't hang as they are. The robot never sees them, so where it believes
   they are doesn't matter.
5. **Upload it and choose it** on Pitwall, then commit it to `src/main/deploy/venues/`, below.
   **Check:** with the robot still and a tag in view, and Pitwall's localization line saying
   *Tracking tags*, `Localization/Pose` is where the robot is, measured from the same origin. (A
   robot put on its start's heading and then carried somewhere facing another way corrects its
   heading from the tags first: [where the robot thinks it's
   facing](localization-check.md#where-the-robot-thinks-its-facing).) [The localization check](localization-check.md) then works in
   the shop too, with the spots measured from the shop's tags.

A tag moved since is a new venue: measure it again, and upload the change.

## Camera settings

A venue also carries its cameras' exposure and gain for its lighting, the only robot settings a
venue keeps: under `types`, `exposureMs` and `gain` for each kind of camera, by its camera type's
name in `Robots.java`, and under `stations` a station's own, by the station's name, where its light
differs. A gain is in the camera's own units, so each kind has its own. Each value is optional; one
left out is the camera type's own ([visor.md](visor.md#exposure-and-gain)). The exposure is a
fixed one, 0.1 to 1000 ms; the gain a whole number, 0 to 65535. They're written by the pit, not by
hand: tune a camera, then keep the value from its card, for every camera of its type or its
station alone. A bare WPILib layout has none.

A station's own settings name the camera type they were kept with (`type`): a station that holds
another kind of camera since runs at that kind's, and the robot says so as it takes the venue,
until a value is kept for the station again. A type or a station the robot has no camera for is
kept in the file and unused, so one venue file can serve two robots; the robot says which in one
line as it takes the venue.

## In the pit

Pitwall's **Pit** view has a **venue** card.
- **Upload venue:** the robot checks the file before keeping it, and lists every problem in words:
  - the field it was measured against, and the field's size;
  - the same set of tags;
  - any tag more than 10 cm or 5° from its official place without a reason;
  - every tag still pairing with its partner on the other half;
  - for a shop, in place of the two above: every tag inside the field's walls;
  - an official venue matching WPILib's layout to 1 mm.
- **Choose:** the robot takes the chosen venue at the start of a loop while disabled, never while
  it drives. The choice stays across reboots and deploys.
- **New venue for this event:** for an event with no survey of the field, makes a venue from the official
  layout as it is, named for the event (type the name in its box), and chooses it: somewhere to keep
  the event's camera settings. It's an `official` venue, so it fits the field wherever the official
  layout does.
- **Download venue file:** gives the file to commit.
- A camera's card keeps its tuned exposure and gain in the chosen venue
  ([visor.md](visor.md#exposure-and-gain)). The robot writes them into the venue's file, which is
  then another file, chosen in the old one's place; an upload kept here is replaced by it, so the
  robot keeps one file for the venue.

The robot keeps uploaded venues outside the deploy folder, so a deploy can't wipe them: on
Systemcore in `/home/systemcore/venues/`, and in the simulator in `build/venues/`. It keeps up to
32; past that, an upload is refused until you delete ones you don't need from that folder.

## What the robot does with it

**The robot's belief changes.** Localization solves images against the venue's tags, and the
cameras' mount checks judge against them, as do places derived from tags. In the simulator, the
simulated world keeps the official field: a venue changes what the robot believes, not where the
tags are.

**What it falls back on.** With no venue chosen, or one the robot can't use, it uses the official
layout, and in the second case a HIGH alert says why.

**A practice field's or shop's venue is never used with the field attached.** If one is chosen
when the field system connects, the robot falls back to the official layout and raises a HIGH
alert until the pit chooses the event's venue.

**Its cameras run at its settings.** A venue's camera settings take effect with it, while
disabled, and the robot says each camera's exposure and gain and where each came from.

**Logged in full.** The chosen file is logged as an input, so a replay uses exactly that venue,
and its cameras' settings.

## Keep it in Git

A venue uploaded at an event, or a camera setting kept in one, lives only on the robot. The card and a MEDIUM alert say **not in
Git** until a build carries the same file. Download it and commit it to
`src/main/deploy/venues/`: a venue there ships with every deploy and can be chosen like an
uploaded one.
