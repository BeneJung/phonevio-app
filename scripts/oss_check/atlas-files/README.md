# atlas-files

Checks `StrayScanner/OrbSlamSwift/AtlasFile.swift` and `SystemAtlas.swift` (OrbSlamSwift/README.md E6 / E8): the
atlas file format, MD5 (System::CalculateCheckSum), `System.SaveAtlas` / `LoadAtlas` (also through
`System.LoadAtlasFromFile` in the settings, the C++ path), exact continuation after a load, and a second
session in the loaded atlas against the original C++.

The C++ cannot be the oracle of the file itself: the Mac build of ORB-SLAM3 has Boost serialization as a
stub and SaveAtlas, LoadAtlas and CalculateCheckSum are stubs (PORTING.md X6). PreSave / PostLoad are
checked against the C++ by `oss_check/map-serialization`. `oracle.cpp` gives what the C++ can give:
upstream's CalculateCheckSum on this Mac's libc++ ("checksum") and the threaded C++ System on two
recordings in one run with `ChangeDataset` ("sessions": the seq schedule of oss_check/local-mapping, i.e.
after every frame the runner waits until LocalMapping and LoopClosing are idle; no pacing).

    scripts/oss_check/atlas-files/build.sh <OrbSlamSwift folder> <outdir> [run]
    <outdir>/atlas_check [--real <euroc folder> <settings.yaml> [--mono] [--frames n]
                          [--session2 <euroc folder 2> [--continue] [--no-behaviour] [--cpp <dir>]]]
    <outdir>/oracle checksum <file>
    <outdir>/oracle sessions <ORBvoc.bin> <settings.yaml> <euroc 1> <euroc 2> [mono] [loc]
    environment: AF_LATENCY=<n> (System.mMapperLatencyFrames; 0 = the C++ seq schedule), OSS_OPTIONS

Without `--real` (about 3 s): sections 1-3. Pass: "ATLAS-FILES CHECK PASSED", exit 0.
`build.sh ... run` (about 25 minutes plus the C++ runs if not cached): all sections on iphone-lego1 /
iphone-lego2 (mono-inertial and mono) and 76f5cdbb01 (mono, 4 maps). C++ runs are cached in
`$ORACLE_CACHE/atlas-files/lego1-lego2_<imu|mono>_<mapping|loc>/` (ORACLE_CACHE defaults to `<outdir>/oracle_cache`; key.txt = oracle.cpp's shasum).
Never rebuilds the ORB-SLAM3 libraries.

## What is compared

1. **MD5**: the seven RFC 1321 vectors; 16 file lengths (block boundaries, 3 MB) and the vocabulary
   against `/sbin/md5`; an unreadable file gives "". `oracle checksum`: upstream's CalculateCheckSum
   (verbatim, CommonCrypto's OpenSSL names) hashes **0 bytes** on the Mac (libc++'s basic_filebuf has no
   showmanyc, so `readsome` returns 0 at once) and gives d41d8cd98f00b204e9800998ecf8427e for every file;
   libstdc++ (Linux, upstream's platform) hashes the whole file. The port hashes the whole file
   (AtlasFile.swift, atlasFileMD5), as upstream on Linux; otherwise the vocabulary check could never fail.
2. **Synthetic atlases** (5 seeds): every serialised member of Atlas, Map, KeyFrame (also fisheye / right
   camera members, IMU, empty and nil cases), MapPoint, Pinhole and KannalaBrandt8 random; write, read,
   a hash per group of members equal; static counters restored; the loaded atlas has no current map.
3. **Damaged files**: missing file (cannotOpen), wrong magic (notAnAtlasFile), version 2
   (unsupportedVersion), 700 truncations, 600 files with flipped bits: never a crash; the counters are
   unchanged after every error.
4. **Real round trip** (`--real`): the port runs on a recording, `System.SaveAtlas`; `AtlasFile.read`
   equals the saved atlas in every member; a fresh System: LoadAtlas with a wrong vocabulary
   (vocabularyMismatch) or a missing file (cannotOpen) leaves it as it was; the real LoadAtlas replaces
   the atlas of tracker / mapper / loop closer; the dump of map-serialization (restored references,
   derived state, rebuilt keyframe database) equals the saved atlas' except for what the C++ does not
   restore either (listed in the output).
5. **Exact continuation** (`--session2 B --continue`; session A = the `--real` recording). Every variant
   runs A from the state of a fresh process (static id counters 0, DUtils::Random as at launch); the random
   state at B's start is the one at the save. Variants:
   - M1: A, the mapper's pending pass finished (as Shutdown does before the C++ saves), poses made
     fixpoints of the loader's quaternion normalisation (Sophus::SE3f(q, t) normalises, in the C++ too),
     SaveAtlas, then ChangeDataset and B in memory;
   - M1k: M1 + only the keyframe database rebuilt as Map::PostLoad does (order, keyframe 0);
   - M2: M1 + Atlas::PostLoad in memory (database emptied first);
   - M2c: M2 + LocalMapping's mlpRecentAddedMapPoints emptied;
   - H: a fresh System gets the live atlas (LoadAtlas' steps after the read), CreateNewMap, SetInertialSensor;
   - Hr: H + the members serialize() does not store set to what a load leaves in them;
   - F: a fresh System made with `System.LoadAtlasFromFile: <M1's file>` in the settings (the C++ path).
   Criteria: **Hr == F** byte for byte (every pose of B, the final keyframes, the state at B's start
   member by member: Mirror over Tracking, LocalMapping, LoopClosing, KeyFrameDatabase, Atlas and every
   keyframe / map point / map), and **M2c == H**. The other pairs are printed with the members that
   differ at B's start (the attribution).
6. **Second session** (`--session2 B`): with mapping and in localisation-only mode, in memory (M0: A,
   ChangeDataset, [ActivateLocalizationMode], B, as the C++ examples with several sequences) and after a load
   (F), against the C++ "sessions" runs in `--cpp <dir>/{mapping,loc}`: tracked frames, frames located in
   session 1's map (reference keyframe in the map that holds session 1's first keyframe) and the first such
   frame, relocalisations, merges, loops, active-map resets, maps at the end, session-2 keyframes in session
   1's map, session-1 keyframes; each value against the C++ min ... max. The C++ runs use the seq schedule,
   so the like-for-like Swift run is `AF_LATENCY=0`.

## Result (4 Dec 2026)

- 1-4 pass (as before): iphone-lego1 mono-inertial (33 keyframes, 1574 points, 10 MB), 76f5cdbb01 mono (4 maps),
  advio-15 mono-inertial: every serialised member equal; restored state equal to the saved atlas except the
  differences the C++ has too.
- 4 on EuRoC MH_01, first half (1841 frames, mono, 245 keyframes, 53 MB; e2e round 1 of 4 Dec): first FAIL on 4
  keyframes (335, 352, 353, 355), pose and the members derived from it. Cause in the check, not the port: about
  1 % of rotations have no fixpoint of the quaternion normalisation (100000 random rotations: 983 none after 8
  rounds, 779 of them 2-cycles one ulp apart), so afFix cannot make the saved pose equal to the loaded one; the
  C++ loader's Sophus::SE3f(q, t) normalises the same way. The check now hashes such poses by a fixed member of
  their cycle (afCanon), lists the keyframes (afHasFixpoint) and counts their Tcw / Twc / Rcw / Rwc / Ow under
  "differences the C++ has too". Then: PASS, the 4 keyframes listed exactly. (Section 5's M1 -> F comparison
  can show the same ulp for such a keyframe.)
- 5 (lego1 -> lego2, mono-inertial, default mapper latency 2; B = 490 frames, merged into A's map at frame 453):
  **Hr vs F: 490 of 490 poses identical, final keyframes identical, state at B's start identical member by
  member.** M2c vs H: identical. The chain of the remaining differences, each state the C++ does not store either:
  - M1 -> M2 (first difference at frame 454, right after the merge): what Atlas::PostLoad changes (seen at B's
    start: the database rebuilt in map order with keyframe 0, which LoopClosing never inserts; in 3 keyframes
    the references to points PreSave did not save cut; keyframe 0's default preintegration; mTrl -0; the
    backups cleared). The database alone (M1 -> M1k) and the rest (M1k -> M2) each change the poses after the
    merge. PostLoad itself is bit-exact with the C++ (map-serialization).
  - M2 -> H (frame 454): a fresh tracker / mapper / loop closer; of all that state only the mapper's list of
    recently added map points matters (M2c == H): in memory, ChangeDataset keeps session A's recent points and
    MapPointCulling of B's first keyframes culls some of them (they change A's map, which the merge uses).
  - H -> F (frame 464): the members serialize() leaves out: map points' mnVisible / mnFound (1 / 1 after a load,
    the C++ default constructor's), mTrack*, mnLastFrameSeen, mnBALocalForKF, mnFuseCandidateForKF, mPosGBA,
    mnBAGlobalForKF; keyframes' mnTrackReferenceForFrame, mnFuseTargetForKF, mnBALocalForKF,
    mbCurrentPlaceRecognition, the *GBA members; maps' mnMapChange / mnMapChangeNotified, msOptKFs,
    mvpReferenceMapPoints. With them as a load leaves them (Hr) the continuation is identical to F.
- 6, against the C++ (seq, 3-5 runs per mode; cached in oracle_cache/atlas-files):
  - mono, mapping, AF_LATENCY=0: every value within the C++ range: merged into session 1's map in all runs
    (C++ 3 of 3), first frame in session 1's map 45 (C++ 45-46), 445 frames there (444-445), session-2 keyframes
    61 / 59 (56-61), session-1 keyframes 48 (48-50). With the default latency 2 also merged (frame 66; fewer
    keyframes, the latency model's known effect, PORTING.md section 2).
  - mono, localisation only: as the C++ in every value: after ChangeDataset (or a load, which also creates a new
    map) Tracking initialises a new map, tracks 24 frames, then stays RECENTLY_LOST: in localisation mode only
    LOST calls Relocalization, so **neither the C++ nor the port relocalises in the loaded map**.
  - mono-inertial, mapping, AF_LATENCY=0: as the C++ in every value: no merge within lego2's 490 frames (C++ 0 of
    5), 473 frames tracked, 2 maps. With the default latency 2 the port merges at frame 453 (B's map reaches the
    inertial state the merge needs earlier; schedule, not the atlas).
  - mono-inertial, localisation only: **the C++ deadlocks** in all 3 runs at lego2 frame 42 ("IMU is not or
    recently initialized. Reseting active map..." -> LocalMapping::RequestResetActiveMap waits for the stopped
    mapper thread forever; upstream: "Localization Mode ... TODO Not available in inertial mode"). The
    sequential port does not deadlock (the mapper's reset runs inside the request, PORTING.md section 2) and goes
    on resetting (29 resets, 187 frames tracked). Not compared.
- M0 (in memory) and F (after a load) give the same statistics in all four modes except the session-2 keyframe
  count after a merge (mono latency 0: 61 vs 59, both within the C++ 56-61): the differences of section 5.
