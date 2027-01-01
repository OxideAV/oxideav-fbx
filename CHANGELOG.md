# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.0.8](https://github.com/OxideAV/oxideav-fbx/compare/v0.0.7...v0.0.8) - 2027-01-01

### Other

- simplify intra-doc links for warning-free rustdoc builds

## [0.0.7](https://github.com/OxideAV/oxideav-fbx/compare/v0.0.6...v0.0.7) - 2026-12-27

### Other

- Require oxideav-core 0.3

## [0.0.6](https://github.com/OxideAV/oxideav-fbx/compare/v0.0.5...v0.0.6) - 2026-12-26

### Other

- contains() in the export sweep (clippy manual_contains)

## [0.0.5](https://github.com/OxideAV/oxideav-fbx/compare/v0.0.4...v0.0.5) - 2026-12-13

### Other

- Repair rustdoc links and mark literal notation as code
- Hostile-value test independent of checkout line endings; fixtures are -text
- Robustness sweep over the typed sweep readers; surface Step held to 64 per span
- Reader performance, whole-file census, README sweep matrix
- Texture placement sweep: every record and connection through the scene round trip
- In-between blend shapes: per-shape FullWeights stations, piecewise targets, writer
- NURBS surfaces, lines and trimmed surfaces: typed records, tessellation, writer
- Animation curves: typed key attributes, evaluator, attribute-preserving writer
- Letter-code C values, ASCII reader for the 2026-11 sweep files, vendored sweep fixtures
- Synthesized curves reuse the source KeyTime ticks
- Export-sweep fixtures: blend-shape FullWeights, sampled KeyAttr block, texture wrap/placement, NurbsCurve write-back
- NurbsCurve geometry: typed record, evaluation join, sampled-line scene surface
- ASCII object names in the binary Name\x00\x01Class shape; float-typed P values widen to D
- API hygiene: non_exhaustive option records, builders, hidden scene stages

### Changed

- Reader performance: uncompressed binary arrays decode straight from
  the input bytes (10.4 MB geometry: 1.96 ms → 0.18 ms, peak heap
  15.2 MB → 10.4 MB); ASCII numbers are scanned in place and typed
  arrays collect directly in their final element type (17.1 MB
  geometry: 32.2 ms → 24.0 ms, peak 17.6 MB → 10.4 MB; largest staged
  ASCII file 244 µs → 194 µs). Parsed trees unchanged. `benches/parse.rs`
  measures both.
- Curve nodes keep their source name and an animation stack its own
  (possibly empty) record set through a scene round trip.

### Added

- `tests/sdk_sweeps_census.rs`: a decode → encode cycle of each of the
  27 sweep files, in both output forms, keeps every object and every
  connection.
- `tests/sdk_sweeps_robustness.rs`: deterministic mutation and
  hostile-value sweeps over the sweep files — the typed readers and
  tessellators return `Ok` or `Err`, never panic. A surface `Step`
  beyond 64 segments per span is held to 64.

- Texture placement sweep (2026-11 §2), binary 7400 / 7500 and ASCII:
  all 46 textures round-trip with every property record
  (`WrapModeU/V`, `UVSwap`, `Translation` / `Rotation` / `Scaling`,
  both pivots, `UVSet`, mapping / blend / use enumerations, alpha) and
  child record (`Texture_Alpha_Source`, `Cropping`, `ModelUV*`) in the
  source's record order. `extras["fbx:texture_bindings"]`
  (`material::TEXTURE_BINDINGS_KEY`) lists every `Texture → Material`
  connection so several textures on one material property — and
  properties outside the typed slots — survive; a texture no typed
  slot references keeps its placement and `UVSet` label.

- In-between blend shapes (2026-11 sweep §4): a `BlendShapeChannel`
  with several `Shape` geometries decodes its per-shape `FullWeights`
  (one float64 percent per shape, connection order) into the typed
  model — the shape at 100 % as the `MorphTarget`'s deltas, every other
  station as a `MorphTarget::inbetweens` entry at `full_weight / 100`,
  evaluated piecewise by `MorphTarget::at_weight` /
  `Primitive::apply_morph_weights`. A channel with no shape at 100 %
  gets its weight-1 deltas from the station table; a channel without
  shapes keeps its slot. `extras["fbx:blend_channels"]`
  (`deformer::BLEND_CHANNELS_KEY`) carries the deformer name, the
  channel's `Properties70`, shape names / order / percents and the
  shapes the typed model has no slot for.
- Writer: station-layout channels (`Properties70` `DeformPercent`
  where non-zero, `DeformPercent` leaf, `FullWeights` per shape, sparse
  `Shape` bodies with `Normals`), from decoded scenes record for record
  and from API-authored `inbetweens`. `DeformPercent` curves keep the
  source's animated channel set and curve-node value.

- NURBS grammar of the 2026-11 sweep, binary 7400 / 7500 and ASCII:
  `FbxNurbsSurface` (orders, dimensions, forms, steps, surface mode,
  knots, `FlipNormals`; U-fastest control grid; `Closed` / `Periodic`
  per direction), `FbxLine` (complement end marks → polylines),
  `FbxTrimSurface` / `FbxBoundary` (untrimmed surface, boundary loops
  of edge curves, trim regions from the connection order and the
  `OuterBoundary` flag, region membership, trimmed tessellation), each
  with `from_element` / `to_element` / `to_mesh`. The older `Nurb` /
  `Patch` families ride along verbatim.
- `geometry_tree` module: a non-polygon geometry and everything
  connected under it decode to one sampled mesh carrying the record
  tree on `extras["fbx:geometry_tree"]`; the encoder writes every
  object back with its `Geometry → Geometry` connections in order and
  the Model sub-type of the geometry. Previously these geometries were
  dropped on re-encode and trim edge curves surfaced as stray nodes.
- Tolerance tessellation: `NurbsCurve::tessellate_within`,
  `NurbsSurface::tessellate_within` / `resolution_within`,
  `NurbsTessellation` (`segments_per_span` or chord `tolerance`),
  `SceneDecodeOptions::with_nurbs` / `with_nurbs_tolerance`; a
  surface's own `Step` sets its per-span resolution.

### Changed

- NURBS curve points are read as homogeneous coordinates (the stored
  `x, y, z` divided by the blended `w`), the convention the sweep pins
  for curves; `Dimension 2` curves evaluate in the `z = 0` plane.

- `anim_curve` module — typed `AnimationCurve` model per the 2026-11
  key-attribute sweep: `KeyAttrFlags` (interpolation, constant mode,
  tangent mode, break / clamp / time-independent / progressive-clamp,
  weighted, velocity and handle-display bits), `KeyAttr` (slopes,
  packed weights and velocities with the documented quantisation, TCB
  words), `KeyAttrRun` run lengths with `compact_runs` / `expand_runs`,
  `Extrapolation` records, `AnimCurve::from_element` / `to_element`,
  and `CurveEvaluator`: constant-standard / constant-next / linear /
  cubic Bézier segments with automatic (plain, time-independent,
  clamped, progressive-clamp), user, broken, TCB and weighted tangents.
  `bound_curves` lists every curve with its stack / layer / target /
  property / channel join. All 62 sweep curves × 3 container flavours
  evaluate to the staged evaluator samples (1825 of 1830 within 1e-4;
  the other five sit beside a minimum-weight handle where the staged
  numbers are not the exact root) and report the staged read-back
  slopes and weights for all 277 keys.
- Scene decode samples every curve through the evaluator
  (`SceneDecodeOptions::curve_tolerance`, `FbxDecoder::with_scene_options`,
  `scene::build_scene_with_options`): all-constant channels become
  `Step` samplers, cubic and mixed channels a refined `Linear` grid.
- Writer: source curves re-emit verbatim (attribute entries, run
  lengths, extrapolation records, `Default`, curve-node channel
  values) while the typed channel still evaluates to them; a curve node
  keeps its source channel set (no curves invented for unanimated
  axes); `Step` samplers write constant keys and cubic-spline `Vec3`
  samplers cubic user-tangent keys.

### Fixed

- A `Lcl` component without a curve holds the curve node's `d|…`
  value (was 0, also for scaling).
- ASCII curves whose `KeyValueFloat` prints whole numbers were dropped.

- `FbxProperty::Char`: a binary `C` byte that is an ASCII letter other
  than `T` / `F` (the extrapolation `Type` codes `R` / `M` / `K` / `A`,
  `Shading: Y`) is kept verbatim by both readers and both writers
  instead of collapsing to a boolean. `FbxNode` / `FbxDocument` derive
  `PartialEq`.
- ASCII reader accepts the 2026-11 vendor-exporter sweep files: bare
  letter codes, `-` inside record names (`Pre-Extrapolation`), and
  arrays typed like their binary counterparts (`KeyAttrDataFloat`
  integers are bit patterns of `f` words, `KeyValueFloat` narrows to
  `f`, whole-valued `Points` / `KnotVector*` / `FullWeights` /
  `Vertices` / `Normals` widen to `d`). The ASCII writer prints
  `KeyAttrDataFloat` words as signed integers.
- Nested body leaves (`Pre-Extrapolation { Type, Repetition }`) ride
  the verbatim body catalogues.
- All 27 sweep files vendored under `tests/fixtures/sweeps-2026-11/`
  with same-form and cross-form container round-trip tests.

- `nurbs_geometry` module + `FbxNurbsCurve`: `Geometry{NurbsCurve}`
  records (`Order` / `Dimension` / `Form` / `Rational` / `Points` /
  `KnotVector`, per the staged `nurbs-curves-ascii-v7200` sample) decode
  to a typed record, join the B-spline engine through the staged
  knot-count relations (`Closed` closes on its first point, `Periodic`
  wraps), surface as a sampled `LineStrip` / `LineLoop` mesh carrying
  the records on `extras["fbx:nurbs_curve"]`, and re-encode as
  `NurbsCurve` geometry.
- Blend shapes: `DeformPercent` body leaves decode (the staged form);
  `FullWeights` per slot on `Primitive::extras["fbx:blend_full_weights"]`;
  writer emits the staged channel / Shape / BlendShape bodies
  (`Version`, `DeformPercent: D`, `FullWeights: d[len(Indexes)]`, empty
  Shape `Properties70`) with ascending Shape `Indexes`.
- Sampled-curve `KeyAttr*` block: `animation::SAMPLED_KEY_ATTR_FLAGS` /
  `SAMPLED_KEY_ATTR_DATA_BITS` / `is_sampled_key_attr_block`,
  `"sampled_block"` on `fbx:key_attrs` entries; the writer puts the
  block on curves it samples in catalogue-free scenes and keeps
  `DeformPercent` curves verbatim.
- Texture `WrapModeU/V` type onto `Sampler::wrap_s` / `wrap_t`
  (`0` → `Repeat`, `1` → `ClampToEdge`) and back.
- Curve nodes driving a geometry property re-wire onto the re-encoded
  geometry (`"geometry_of"` aux targets).
- `IndexToDirect` normal layers re-encode pooled
  (`fbx:normals_reference`); authored-empty `NodeAttribute`
  `Properties70` blocks survive.
- `tests/export_sweeps.rs` over the six 2026-09 sweep fixtures, with a
  skip-if-absent headless `blender` import comparison.

- `with_<field>` builder setters on `AsciiWriterOptions`,
  `WriterOptions`, `SceneEncodeOptions`, `TessellationOptions` and
  `FbxEncoder`, so callers build them from `Default` / `new()`
  without struct literals.

### Changed

- Texture placement `Rotation` reads / writes in radians (the unit of
  every staged texture rotation record); the writer keeps the source's
  own `Properties70` record shapes when values are unchanged.
- ASCII parser surfaces `"ClassTag::Name"` object names (and the
  `SceneInfo` / `TextureName` / `Media` strings) as
  `Name\x00\x01ClassTag`; the ASCII writer renders them back. Decoded
  ASCII names lose their `Model::` / `Material::` prefix.
- ASCII `P` records of a float typeName widen integer-lexed values to
  `D`.

- `#[non_exhaustive]` on the option records `AsciiWriterOptions`,
  `WriterOptions`, `SceneEncodeOptions`, `TessellationOptions`,
  `FbxEncoder`, the decoded records `ObjectTypeDefinition` and
  `PRecord`, and the `PValue` enum. Left exhaustive (format-fixed):
  `FbxProperty`, `FbxOutputForm`, `InheritType`, `RotationOrder`,
  `NurbsForm`, and the node-tree records `FbxNode` / `FbxDocument` /
  `FbxFooter`, `TransformChain`, `ParentFrame`.
- `#[doc(hidden)]` on the scene-builder stage modules `anim_writer`,
  `animation`, `constraint`, `deformer`, `documents`, `geometry`,
  `geometry_kind`, `globals`, `header_info`, `lights_cameras`,
  `material`, `node_attribute`, `opaque`, `pose`, `takes`.

### Fixed

- Animation elements carry the `AnimStack` / `AnimLayer` /
  `AnimCurveNode` / `AnimCurve` class tags; clusters and blend-shape
  channels carry `SubDeformer`.
- `GlobalSettings` doubles use the documented `"double", "Number", ""`
  shape.
- A decoded texture that authored no `UVSet` no longer gains one on
  re-encode.
- Curves the writer synthesizes next to catalogued source curves reuse
  the source `KeyTime` ticks instead of the f32-seconds approximation
  (frame-exact ticks on the sweep fixtures).

## [0.0.4](https://github.com/OxideAV/oxideav-fbx/compare/v0.0.3...v0.0.4) - 2026-11-07

### Fixed

- unroll single-element loops in globals (clippy 1.99 single_element_loop)

### Other

- Licence metadata: MIT
- edition 2024, MSRV 1.95
- lib docs: resolve the Scene3D intra-doc links through oxideav_mesh3d
- synthetic-scene fixed-point law; README round-trip fidelity section
- opaque Objects passthrough, Texture/Video leaves, BindPose leaves — census fully closed
- welded re-encode — original control points, n-gons, Edges domain, Layer blocks
- stack/layer catalogue, auxiliary curve nodes, verbatim source curves with KeyAttr passthrough
- verbatim scene-wide record sets merged with the typed picks by name
- verbatim record + leaf passthrough on every Model and NodeAttribute
- re-emit the file's own PropertyTemplate bodies verbatim
- verbatim material records, orphan textures, base64 Content in ASCII form
- bind Model->Cluster edges; named Skin/Cluster elements with the fixture's leaf set
- fixed-point harness over the staged corpus; deterministic channel + attribute order

### Changed

- Licence metadata corrected to MIT (the crate's licence): `Cargo.toml` `license` field and README now agree with `LICENSE`, which is replaced with the MIT text.
- edition 2024, MSRV 1.95.

### Added

- `tests/fixed_point.rs` — decode → encode → decode **fixed-point
  harness** over the whole staged fixture corpus (binary + ASCII
  output forms): a per-feature typed-scene fingerprint diff (parity
  law: nothing the reader surfaced is dropped or degraded by one
  writer pass; fixed-point law: the writer converges after one pass)
  plus a wire-record census (every semantic record path in the
  fixture reappears in the re-encode), plus a synthetic-scene law over
  API-authored content the corpus lacks (morph targets + strided
  weight animation, a two-joint skin, spot light, orthographic camera,
  two UV sets, colours, tangents, multi-material slots). All laws now
  hold with an empty allow-list; only the documented ASCII form limits
  (binary-only `FileId` / `CreationTime` / `Creator`, footer id) are
  excused.

- Material property coverage: every material's own `Properties70`
  records ride verbatim on `Material::extras["fbx:material_records"]`
  (plus `fbx:material_version` / `fbx:multi_layer`), and the writer
  re-emits them untouched unless the typed PBR fields were edited —
  in which case the typed values win for the mapped names and every
  other record still rides along. `Version` / `ShadingModel`
  (authored spelling) / `MultiLayer` body leaves are emitted,
  `Shininess` is written as the exact inverse of the decode-side
  roughness mapping, and the `FbxSurfacePhong` template body (from
  the SDK-authored staged fixture) is emitted unless every material
  is lambert-shaded.
- `Definitions` completeness: the file's own `PropertyTemplate`
  bodies ride verbatim on `Scene3D::extras["fbx:property_templates"]`
  and the writer re-emits them per class (built-in fixture-staged
  bodies only for classes the source carried none for), per the
  docs' "consume the template it is given, per file" rule — a mixed
  light + camera attribute set keeps its producer's `FbxCamera`
  body, a Blender-written 24-record Phong body stays 24 records.
- Node-level record coverage: every `Model`'s own `P` records and
  body leaves ride on `Node::extras["fbx:model_records"]` /
  `["fbx:model_leaves"]`, and every `NodeAttribute`'s (light, camera,
  limb, null, …) on `fbx:node_attribute_records` /
  `fbx:node_attribute_leaves` / `fbx:node_attribute_name`. The writer
  re-emits each set verbatim while the typed transform / light /
  camera still decodes from it (rotations compared as rotations, so
  an equivalent Euler branch is not an edit), else the typed records
  win for the mapped names and the rest still rides along; the `Lcl`
  triple is always written and `Version` leads every Model body.
- Scene-wide section coverage: `GlobalSettings` (`fbx:global_settings_records`)
  and the header `SceneInfo` object (`fbx:scene_info_records` /
  `fbx:scene_info_leaves` / `fbx:scene_info_header` / the full
  `fbx:meta_data_leaves`) ride verbatim, and the writer merges its
  typed records into each set by name — a raw record is kept
  verbatim while its value still matches, replaced only when the
  typed field was edited — so `LastSaved|*`, `Original|FileName` /
  `DateTime_GMT`, `SrcDocumentUrl`, `TimeMarker`, empty `MetaData`
  fields and the producer's record order all survive. `Documents`
  always writes `ActiveAnimStackName`.
- Animation completeness: the stack / layer catalogue
  (`fbx:anim_stacks` — every `AnimationStack`'s records and layers,
  curve-less takes included) and every curve node the typed
  extraction leaves (`fbx:aux_curve_nodes` — custom-property
  animation such as the SDK fixture's `mr displacement …` slots,
  curve-less nodes, with their `AnimationCurve` bodies verbatim) ride
  on `Scene3D::extras` and re-emit. Emitted curves carry `Default` /
  `KeyVer`, curve nodes their `d|X` / `d|Y` / `d|Z` defaults, fresh
  stacks a synthesised `LocalStart` / `LocalStop` / `ReferenceStart`
  / `ReferenceStop` span, and the uninterpreted `fbx:key_attrs`
  catalogue now also carries each source curve's own key grid, so
  the writer re-emits the *original* per-axis `AnimationCurve`
  verbatim (`Default` / `KeyVer` / `KeyAttrFlags` / `KeyAttrDataFloat`
  / `KeyAttrRefCount` included) whenever the typed channel still
  samples identically from it — all 90 of the skin-anim fixture's
  curves — and falls back to the union-grid curve only for an edited
  channel.
- Welded geometry: the decoder surfaces the raw `PolygonVertexIndex`
  (`fbx:polygon_vertex_index`), the element's `Properties70`
  (`fbx:geometry_records`) and data-less layer shells
  (`fbx:empty_layers`); the writer re-emits the **original
  control-point table and n-gon polygon structure** whenever the
  per-corner buffers still agree with them (de-fanning every
  attribute layer back to polygon corners), the `Edges` domain +
  `ByEdge` / `ByPolygon` smoothing from the decoded pairs, the
  material layer in its source mapping (`AllSame` / `ByPolygon`),
  `IndexToDirect` UV pools, `GeometryVersion`, and the `Layer`
  binding blocks — with cluster / blend-shape `Indexes` remapped to
  control points. An edited mesh falls back to the expanded
  triangle-list form.
- Opaque object passthrough (`opaque` module): `Objects` elements of a
  class this crate has no typed home for (the SDK fixture's
  `CollectionExclusive` display layer) ride verbatim on
  `Scene3D::extras["fbx:opaque_objects"]` with their connections and
  re-emit with edges to scene nodes / the document root rebuilt.
- Texture / Video body leaves (`Type` / `TextureName` / `Media` /
  `ModelUV*` / `Texture_Alpha_Source` / `Cropping`; `Type` /
  `UseMipMap`), the Video's own records (`Path` / `RelPath`) and the
  authored `UVSet` string ride on `fbx:texture_records` and re-emit;
  the BindPose element carries its `Type` / `Version` / `NbPoseNodes`
  leaves.
- Textures referenced by no material (the staged fixture's orphan
  embedded texture) are emitted too; `Texture` elements follow
  texture-index order so ids survive a round trip.
- ASCII output form: binary `R` blobs render as a quoted base64
  string (the staged fixture's embedded `Video.Content` form), and
  the binary-only `FileId` / `CreationTime` / `Creator` top-level
  records are omitted, so every staged fixture now re-encodes as
  ASCII.

### Fixed

- ASCII embedded media: an ASCII `Video.Content` string was handed
  through as the image bytes; it is base64 text (the staged
  fixture's payload decodes to a TGA header) and is now decoded.
- Skin decode: a `Cluster` whose bone `Model` is wired as the
  connection's *child* (`C: "OO", <model>, <cluster>` — the form the
  staged `skin-anim-binary-v7400.fbx` fixture carries) was silently
  dropped, losing the whole skin. Both edge directions now bind. The
  skeleton takes the Skin element's display name, skins materialise
  in document order, and the writer emits the fixture-observed
  element shape (named Skin / per-bone Cluster elements, `Version`,
  `Link_DeformAcuracy`, `UserData`, identity
  `TransformAssociateModel`, Model → Cluster edge).
- Decode determinism: `Animation` channel order and `LightId` /
  `CameraId` assignment followed hash-map iteration, so two decodes
  of the same bytes could bind channels / attributes to different
  indices. Both now follow document order.

## [0.0.3](https://github.com/OxideAV/oxideav-fbx/compare/v0.0.2...v0.0.3) - 2026-08-30

### Other

- README + CHANGELOG for the mesh3d 0.0.6 typed morph adoption
- typed morph-surface round trips + validate pins
- adopt mesh3d 0.0.6 typed target names + sampled MorphWeights synthesis
- adversarial NURBS constructor sweep
- NURBS engine coverage + wire-payload docs-gap note
- analytic NURBS ground truth + generative totality sweep
- B-spline/NURBS evaluation + tessellation engine
- one BlendShape deformer per geometry, not per node
- round-trip the remaining 3.1 authored texture scalars
- close the fixture UVSet re-encode loop; slot-table label resolution
- enforce the ratified 4a axis-triple coherence on decode
- adopt the mesh3d 0.0.5 texture-reference and node-weight surfaces
- widen integer-narrowed ASCII arrays; surface UV-set names
- second-generation closure for wire-authored blend shapes
- blend-shape completeness — static DeformPercent, multi-target morph animation, deterministic slots
- pin the KeyAttr catalogue against the skin-anim fixture's 90 curves
- include the c byte-array variant in the generative writer/reader closure
- two staged-corpus decode gaps closed + docs-fixture validation suite
- emit the §3 staged Definitions template bodies
- full Constraint grammar round-trip per fbx-constraint-grammar.md
- surface raw KeyAttr payloads on fbx:key_attrs, uninterpreted
- implement the doc §4 InheritType world-transform products
- typed axis convention from the pinned §4a integer table, both directions
- clippy lint fixes in the chain property sweep (byte grouping, doc indentation)
- fixed-seed randomized sweep over the transform-chain math
- de-compose chain-bearing channels back to authored Lcl curves
- document the full node-transform-chain composition + encode mirror
- animated Lcl values compose through the transform chain
- node-pivot-chain synthesis on encode
- full doc-§1 chain composition replaces the reduced-chain guard
- state fixture provenance without enumerated denials or importer-source paths
- Model prop2 subtype discriminator round-trip
- FileId / CreationTime / Creator top-level provenance round-trip
- Shading / Culling Model-leaf round-trip
- README + lib docs: round 433 — binary footer closure, C bool token canon, BindPose round-trip
- bounded footer-path fuzz sweep
- re-emit the BindPose element from fbx:bind_pose extras
- thread the binary footer id through Scene3D extras
- stage the box-binary-v7400.fbx fixture + byte-faithful whole-file re-encode closure
- C boolean wire byte is the ASCII T/F token, not just the LSB
- IndexToDirect with no index sub-record resolves as identity
- fill CompressedLength with the raw byte length for Encoding==0 arrays
- emit the trailing footer block + the observed empty-body canon
- decode the trailing footer block (observer-derived from the staged v7400 fixture)
- README + CHANGELOG: round 413 — Documents/References, Definitions census + templates, hostile-input hardening
- deterministic bounded fuzz sweeps over both front-ends
- cap body nesting at the shared MAX_NODE_DEPTH limit
- harden the record reader against three hostile-input aborts
- pin end-to-end template-default resolution through the encoder
- synthesise the $7b PropertyTemplate default sets
- derive the Definitions census from the emitted Objects tree
- emit the Documents + References sections in $7 order
- decode the Documents section catalogue onto Scene3D extras
- pin the legacy Index reference mode as an IndexToDirect alias
- prove fixture Edges arrays are the complete deduplicated edge sets
- document Edges array + LayerElementSmoothing support
- re-emit Edges + LayerElementSmoothing for round trips
- decode Edges array + LayerElementSmoothing (ByEdge/ByPolygon)
- document ByPolygon/AllSame mapping + compcol deflate backend
- 32-bit vs 64-bit Node Record offset-width parity
- ByPolygon normals survive decode->encode->decode round-trip
- migrate deflate backend miniz_oxide -> compcol
- flatten ByPolygon + AllSame LayerElement mapping modes
- add CI / crates.io / docs.rs / MIT-license badges
- README + CHANGELOG for the round-384 encoder round-trip parity drive
- encoder extra-layer + binormal re-emission from extras (round 384)
- encoder GlobalSettings parity + LimbNode/Null kind-marker re-emission (round 384)
- encoder Takes + FBXHeaderExtension authoring-metadata emission (round 384)
- encoder Light / Camera NodeAttribute emission (round 384)
- encoder skin + blend-shape deformer emission with DeformPercent animation (round 384)
- encoder multi-material slot-table emission (round 384)
- encoder multi-UV-set + vertex-colour + tangent layer emission (round 384)
- neutralize reference-SDK naming in scene_writer doc comment
- README + CHANGELOG + lib docs for the round-377 Scene3D encoder
- encoder animation-curve emission — Stack/Layer/CurveNode/Curve graph (round 377)
- encoder GlobalSettings emission — UnitScaleFactor + axis ints (round 377)
- encoder texture/Video emission + OP material-slot wiring (round 377)
- encoder round-trip integration tests — normals/UVs/hierarchy/materials/ASCII/deflate (round 377)
- Scene3D → FbxDocument encoder + Mesh3DEncoder impl (round 377)
- Round 367: binary-front-end synthetic for node transforms + README/CHANGELOG
- Round 367: static Model node local-transform decode (Lcl T/R/S → Transform::Trs)
- neutralize residual third-party-parser symbol names missed by the r363 provenance scrub
- clean-room provenance scrub — purge ufbx symbol/path citations (round 363)
- decode FBXHeaderExtension authoring metadata onto Scene3D::extras (grammar §7a)
- decode the Takes section onto Scene3D::extras (grammar §7e)
- refresh to current status, drop per-round changelog cruft
- Round 301: LayerElementTangent / LayerElementBinormal decode
- decode multiple LayerElementNormal layers
- Round 280: Definitions / PropertyTemplate decoding + template-default resolution
- surface non-Mesh Geometry §6 subtype discriminator (round 271)
- Round 263: Properties70 flag-discriminating iterators
- Round 249: Properties70 "Compound" typeName-discriminating accessor
- drop release-plz.toml — use release-plz defaults across the workspace
- Round 246: Properties70 typeName-discriminating scalar accessors
- Round 243: Properties70 typeName-discriminating accessors
- Round 240: PropertyMap::as_i64 lossless KTime/ULongLong accessor
- Round 235: NodeAttribute "LimbNode" / "Null" discriminator surfacing
- scrub decorative "matches ufbx" wording in README + CHANGELOG
- round 226 — derive bind-pose bone_to_parent
- lib.rs doc — surface round 219 GlobalSettings in crate-level comment
- Round 219: GlobalSettings P-record decode + Scene3D::unit / extras
- Round 213: ASCII FBX writer (closes round-200 NYI tail)
- Round 207: Light / Camera NodeAttribute surfacing
- stage cubes-ascii-v7500.fbx in tests/fixtures/ for per-crate CI
- Round 200: ASCII FBX reader (decoder accepts `; FBX` banner)
- scrub residual decorative-attribution prose ahead of Hat-2

### Changed

- Round 452 — **mesh3d 0.0.6 typed morph surfaces adopted.**
  `BlendShapeChannel` display names now decode onto the typed
  `Mesh::target_names` (pushed exactly when a target is, so
  `Scene3D::validate`'s length rule holds across several
  `BlendShape` deformers on one geometry) instead of the
  `Primitive::extras["fbx:morph_target_names"]` side-channel, which
  the decoder no longer writes; the encoder reads
  `Mesh::target_names` first and keeps the extras key as a fallback
  for callers still authoring it. The merged `DeformPercent` →
  `MorphWeights` channel is built through
  `AnimationSampler::morph_weights` + `AnimationChannel::new`, and
  the encoder recovers per-key weight vectors through
  `morph_weight_stride` / `morph_weight_frames` — which also fixes a
  `CubicSpline` `MorphWeights` sampler emitting a 3×-mis-strided
  table: its centre values are now the `DeformPercent` keys. Typed
  texture transforms and `Node::weights` overrides were already
  adopted (rounds 44x); `MorphTarget::inbetweens` stays empty in
  both directions — the FBX in-between station grammar is pinned by
  no staged doc. Five round-trip pins (`tests/morph_typed_surfaces.rs`)
  cover both wire forms with `validate()` green before and after.

### Added

- Round 449 — **B-spline / NURBS evaluation + tessellation engine**
  (`nurbs` module). Validated typed model for rational B-spline
  curves and tensor-product surfaces (`NurbsCurve` / `NurbsSurface`,
  open / closed / periodic forms), evaluation via the Cox–de Boor
  recursion with the `0/0 := 0` repeated-knot convention, first
  derivatives (rational quotient rule), analytic surface normals with
  a degenerate-pole nudge, and tessellators emitting
  `oxideav_mesh3d::Primitive`s at a configurable resolution
  (`TessellationOptions`; surfaces → indexed `Triangles` with
  positions / normals / parameter UVs, open curves → `LineStrip`,
  periodic curves → seamless `LineLoop`). Construction validates
  everything (finite values, knot monotonicity + counts, strictly
  positive weights, periodic knot-shift consistency, non-degenerate
  domain) so evaluation is total, and tessellation resolutions are
  capped (`MAX_TESSELLATION_VERTICES`) against hostile-resolution
  memory bombs. Pinned against analytic ground truth: rational
  quadratic quarter/full circles, clamped cubic midpoint, bilinear
  plane + its exact normal, finite-difference derivative checks,
  periodic seam `C^1` continuity, full-multiplicity interior-knot
  totality. The decode-side join from FBX `Geometry` records
  (subtypes `"NurbsCurve"` / `"NurbsSurface"` / `"TrimNurbsSurface"`
  / `"Boundary"` / `"Line"`) remains gated on the wire payload
  grammar being staged — `docs/3d/fbx/fbx-binary-properties70.md` §6
  point 3 enumerates only the subtype names, and no staged fixture
  carries such a geometry; `geometry_kind` keeps surfacing the
  discriminator until then.

### Fixed

- Round 446 — **shared morphed meshes no longer double their morph
  targets through re-encode.** FBX hangs the `BlendShape` deformer
  (and its channels) off the `Geometry` element, but the encoder
  emitted one deformer per *node* with the mesh — so a mesh shared
  by two nodes received two deformers on one geometry, and the
  re-decoded mesh carried every morph target twice. The deformer
  writer now emits one `BlendShape` per geometry (first node with
  the mesh emits; later nodes bind their animation to the same
  channel ids). Consequence, documented: with divergent per-node
  `Node::weights` overrides on ONE shared geometry, the first node's
  effective weights are what the wire carries — FBX cannot express
  two blend states on one shared geometry.

- Round 446 — **integer-narrowed ASCII arrays no longer drop layer
  payloads.** The ASCII front-end's `Key: *N { a: … }` typed-array
  bodies carry no element type, so an all-integer-valued *float*
  payload narrows to `I32Array` on parse — and the geometry pullers
  (`Vertices`, the vec2/vec3/vec4 LayerElement pullers, the scalar
  `TangentsW` / `BinormalsW` puller) only accepted `d` / `f` arrays,
  silently dropping the layer (or erroring on `Vertices`). The staged
  `texture-video-ascii-v7500.fbx` fixture demonstrates the real-world
  shape: its first `UV` array is literally `1,0,0,0,…` (all corner
  UVs on the unit square), so the box's **primary UV channel was
  silently dropped** while the fractional second channel survived.
  All float-consuming geometry reads now widen `i` / `l` arrays via a
  shared `float_array` helper; the fixture's box mesh decodes with
  both UV channels.

### Added

- Round 446 — **§4a axis-triple coherence guard.** The freshly
  ratified `docs/3d/fbx/fbx-node-transform-chain.md` §4a pins, from
  staged bytes, that the `GlobalSettings` axis triple declares three
  *distinct* axes exhausting `{0, 1, 2}` (`UpAxis` / `FrontAxis` /
  `CoordAxis` = "the remaining (right) axis"). Decode now enforces
  that structural fact instead of typing incoherent claims:
  `UpAxis == FrontAxis` leaves both `Scene3D::up_axis` /
  `front_axis` at their defaults with
  `extras["fbx:axis_convention_inconsistent"] = "up_front_equal"`
  (raw ints stay on extras as before), and a `CoordAxis` colliding
  with a self-consistent up/front pair keeps up/front typed but
  surfaces `"coord_axis_collision"`. The docs-fixture sweep now also
  asserts, per fixture, `CoordAxis == 0` (the remaining index on the
  Maya-lineage `1 / 2 / 0` triple) and that the guard stays silent
  on all seven staged files.

- Round 446 — **oxideav-mesh3d 0.0.5 texture-reference surface
  adopted (`TextureRef::uv_set` join + typed
  `TextureRef::transform`), both directions.** The `Texture`
  element's `Properties70` is now decoded against the staged
  `FbxFileTexture` template (`docs/3d/fbx/fbx-property-templates.md`
  §3.1):
  - **`UVSet` → `TextureRef::uv_set`.** The effective `UVSet`
    KString (own record overlaying the template's `"default"`) joins
    against the bound meshes' `fbx:uv_set_names` channel labels to
    select the typed UV-channel index — the staged texture-video
    fixture's `UVSet = "UVChannel_1"` resolves to channel 0
    (pinned test-side against the fixture bytes). Unmatched labels
    keep the default channel 0. The encoder emits the inverse: a
    `P: "UVSet", "KString"` record naming the referenced channel
    with the same label the emitted `LayerElementUV` `Name` leaf
    carries (authored labels re-emitted from `fbx:uv_set_names`,
    unnamed channels synthesize `map{k+1}` on both records so the
    join closes), so a non-zero `uv_set` survives
    decode → encode → decode in binary and ASCII forms.
  - **`Translation` / `Rotation` / `Scaling` → typed
    `TextureRef::transform`** (the mesh3d `KHR_texture_transform`
    surface), literal reading: `offset` = the authored translation's
    first two components, `rotation` = the third rotation component
    in degrees (the convention every staged FBX rotation record
    uses) converted to radians, `scale` = the first two scaling
    components. The §3.1 template defaults are the identity
    placement, so *authored-vs-absent equals own-record presence* —
    matching mesh3d's `None` = "no transform declared" contract
    exactly, and an authored identity round-trips as
    `Some(IDENTITY)`. The typed attach happens only when the
    placement is purely 2D and pivot-free (`Translation.z == 0`,
    `Rotation.x/y == 0`, `Scaling.z == 1`, zero
    `TextureRotationPivot` / `TextureScalingPivot`, `UVSwap`
    false) — the pivot composition order and the `UVSwap`
    interaction are pinned by no staged doc, so those placements
    stay raw-only rather than mis-typed. The encoder re-derives the
    three `Vector` records from a typed transform (radians →
    degrees).
  - **Raw untypable records round-trip** on
    `Scene3D::extras["fbx:texture_records"]` (keyed by scene texture
    index): `WrapModeU` / `WrapModeV` (the wrap-enum value table
    beyond the observed default `0` is a staged-docs gap — the
    typed `Sampler` deliberately keeps its default repeat/undefined
    state rather than guess), `UVSwap`, `UseMipMap`, the remaining
    §3.1 authored scalars (`TextureTypeUse` / `CurrentMappingType` /
    `CurrentTextureBlendMode` / `PremultiplyAlpha` / `UseMaterial` /
    `Texture alpha` — the staged fixture authors
    `CurrentTextureBlendMode = 0`, differing from the template
    default `1`, and `UseMaterial = 1`; both pinned test-side),
    non-zero pivots, and any placement triple the typed transform
    could not carry — all re-emitted verbatim onto the `Texture`
    element's `Properties70` on encode, in binary and ASCII forms. FBX
    declares no min/mag filter records at all, which mesh3d 0.0.5's
    `Option`-shaped `Sampler` filters now model exactly (`None` =
    undefined; previously an absent filter silently became an
    explicit trilinear on the mesh3d side).

- Round 446 — **`Node::weights` per-instance morph overrides
  (mesh3d 0.0.5) adopted on encode.** Each emitted
  `BlendShapeChannel`'s static `DeformPercent` record now carries
  the owning node's *effective* blend state
  (`Scene3D::effective_morph_weights`, the static node > mesh half
  of the §3.7.4 precedence chain) instead of the shared
  `Mesh::weights` rest state — the deformer tree is emitted per
  node, which is exactly the granularity the override needs, so two
  nodes sharing intent but carrying divergent static blend states
  emit their own values. FBX stores blend weights at geometry level
  only (the `BlendShapeChannel` hangs off the `Geometry`'s
  `BlendShape` deformer), so on re-decode the value comes back on
  `Mesh::weights` with the effective chain preserved exactly; this
  closes the round-442 documented lossy edge ("per-instance
  node-level weight overrides await an `oxideav-mesh3d` release
  carrying `Node::weights`").

- Round 446 — **texture-video fixture re-encode closure.** The
  staged fixture's `UVSet` join + `UVChannel_1` / `UVChannel_3`
  channel labels survive a full `decode → encode → decode` cycle in
  binary and ASCII forms (docs-fixture test, skip-cleanly-when-
  absent); the encoder's UVSet-label resolution also walks the
  multi-material `fbx:material_slots` table so non-slot-0 materials'
  textures name their channels too.

- Round 446 — **UV-set names surfaced
  (`Primitive::extras["fbx:uv_set_names"]`).** Each resolved
  `LayerElementUV`'s authored `Name` leaf (the fixture-observed
  channel label, e.g. `"UVChannel_1"` / `"UVChannel_3"` in the staged
  texture-video fixture) is recorded in channel order, one entry per
  surfaced `Primitive::uvs` set, so a `Texture` element's `UVSet`
  KString can join back to a channel index and the encoder can
  re-emit the authored labels.

- Round 442 — **static `DeformPercent` round-trip
  (`Mesh::weights`).** Each `BlendShapeChannel`'s static
  `DeformPercent` `Properties70` record (0..100 wire percentage — the
  in-tree blend-shape tree note in `crate::deformer`) now decodes,
  divided by the new `deformer::DEFORM_PERCENT_SCALE`, into the
  matching `oxideav_mesh3d::Mesh::weights` slot (the direct
  glTF-style §3.7.2.2 blend factors, `1.0` = fully applied), closing
  the documented "static per-target morph weights have no FBX
  read-back home" encoder lossy edge: the encoder emits a
  `Properties70 { P: "DeformPercent", "Number", "", "A", w×100 }`
  block on every emitted channel. The typeName/flag shape is
  provisional — the `FbxBlendShapeChannel` template body is a
  staged-docs residual (`docs/3d/fbx/fbx-property-templates.md` §5) —
  and the decode side reads the scalar typeName-agnostically. An
  absent record still decodes as weight `0.0` (no template default
  exists to resolve).

- Round 442 — **multi-target morph animation, both directions.**
  Previously every `DeformPercent` curve on a node clobbered a single
  one-weight-per-key `MorphWeights` sampler (last channel won), and
  the encoder emitted one curve wired to the node's **first**
  `BlendShapeChannel` only. Decode now buckets each curve by its
  channel's morph-target slot (`deformer::MorphChannelBinding` — the
  deformer pass records node + slot per channel) and merges every
  slot onto a union keyframe grid into ONE strided `MorphWeights`
  channel per node per stack (value-table stride = the mesh's
  morph-target count, per the `oxideav_mesh3d` sampler contract),
  with unanimated slots holding their static rest weight and wire
  percentages scaled ÷100 to blend factors. Encode inverts exactly:
  one `AnimationCurveNode` + `d|DeformPercent` curve per slot (×100),
  each OP-connected to the matching emitted channel.
  `animation::extract_animations` gains the per-node statics
  parameter; `deformer::DeformerOutput::channel_targets` now maps to
  `MorphChannelBinding` (was a bare `AnimationTarget`).

- Round 442 — **blend-shape determinism + authored channel names.**
  `BlendShape` deformers are materialised in **document order**
  (previously hash-map order — with two deformers on one geometry the
  morph-target slot assignment was nondeterministic across runs), and
  each channel's authored display name (object-header name property,
  class join stripped) surfaces in slot order on
  `Primitive::extras["fbx:morph_target_names"]`; the encoder re-emits
  the authored names on the `BlendShapeChannel` / `Shape` elements
  (fallback `Target{i}`), so names survive decode → encode → decode
  in binary and ASCII forms. In-between shapes stay collapsed to the
  most-recent `Shape` connection: the multi-`Shape`-per-channel
  activation grammar is pinned by no staged doc (acquisition item).

- Round 439 — **`GlobalSettings` axis integers → typed
  `Scene3D::up_axis` / `front_axis`, both directions.** The freshly
  extended `docs/3d/fbx/fbx-node-transform-chain.md` §4a pins the axis
  convention integers from staged fixture bytes (**`0 = X`, `1 = Y`,
  `2 = Z`**, with the `*Sign` siblings as separate `+1` / `−1`
  ints), closing the previous "int → `Axis` table absent" gap.
  Decode now sets `Scene3D::up_axis` / `front_axis` from the
  `UpAxis` / `UpAxisSign` / `FrontAxis` / `FrontAxisSign` records
  (FBX `FrontAxis` semantics surfaced literally — the axis pointing
  towards the viewer, so Maya exports decode as `front_axis = PosZ`;
  an absent `*Sign` defaults to `+1`, the only observed value;
  out-of-table ints leave the `Scene3D::new` defaults with the raw
  ints still on `extras`). Encode synthesises the six axis records
  from the typed fields for scenes without round-tripped
  `fbx:*_axis*` extras (`CoordAxis` = the remaining index with the
  observed `+1` sign, `OriginalUpAxis` = the §4a `−1` not-recorded
  sentinel); round-tripped extras still win verbatim. New public
  surface: `globals::{axis_from_ints, axis_to_ints}`.

- Round 439 — **`InheritType` world-transform composition.** The
  `docs/3d/fbx/fbx-node-transform-chain.md` §4 products (previously
  the doc's open item, so the crate only surfaced the raw enum) are
  now implemented by the new `inherit` module:
  `InheritType::{RrSs, RSrs, Rrs}` with the pinned `0`/`1`/`2` wire
  ints, `inherit_type_of` reading the decode-side
  `extras["fbx:inherit_type"]` surface, `compose_world` applying one
  step of the mode table (`0`: `P_R·L_R·P_S·L_S`; `1`:
  `P_R·P_S·L_R·L_S` — exactly naive matrix concatenation, which is
  why ordinary Maya exports, whose Models carry `InheritType = 1`,
  render correctly under plain scene-graph composition; `2`:
  `P_R·L_R·(P_S·p_s⁻¹)·L_S`), and `world_transforms(&scene)` walking
  a decoded scene graph. Translation stays outside the product in
  all modes (parent's full world matrix applied to the §1
  chain-local translation); chain-bearing nodes recompose their
  authored `fbx:lcl_*` extras at f64 precision; the §2 geometric TRS
  stays excluded (post-multiply
  `node_transform::geometric_transform` for the node's own mesh).
  Verified in-tree against the literal §4 matrix products and
  end-to-end through the binary decoder (three siblings, one per
  mode, under a non-uniformly-scaled parent).

- Round 439 — **raw `KeyAttrFlags` / `KeyAttrDataFloat` /
  `KeyAttrRefCount` surfacing.** `docs/3d/fbx/GAP-TRACKER.md` tracks
  the key-attribute bitfield with **no value assignment recorded**
  (the admissible route is an export-sweep observation, still
  pending), so the crate now implements exactly what is pinned and
  no more: `animation::extract_key_attr_catalogue` walks every
  `AnimationCurve`, and each curve carrying any of the three
  sub-records lands verbatim on
  `Scene3D::extras["fbx:key_attrs"]` — stack / target / property /
  axis join key (resolved through the `Connections` chain), the
  `flags` / `ref_count` integer arrays as-is, the data floats as
  lossless IEEE-754 bit patterns (`data_bits` — NaN payloads can't
  ride JSON floats), and the curve's `key_count`. No bit is
  interpreted (sampling stays linear) and encode does not re-emit
  the records: the decode side resamples per-axis curves onto a
  union keyframe grid, and stretching an uninterpreted per-key
  attribute table onto a new grid needs exactly the semantics the
  docs don't pin.

- Round 439 — **`Constraint` grammar round-trip** per the freshly
  staged `docs/3d/fbx/fbx-constraint-grammar.md`. New `constraint`
  module: decode surfaces every `Objects { Constraint }` element on
  `Scene3D::extras["fbx:constraints"]` (name, kind display string,
  inner `Type:` leaf, `MultiLayer`, own `Properties70` verbatim with
  kind-tagged values, and the doc §3 `OP`-wired target slots
  resolved to scene node indices), plus the per-kind
  `PropertyTemplate` bodies on `["fbx:constraint_templates"]`; the
  encoder re-emits the elements, the free-floating `OP` wiring and
  the multi-template `ObjectType: "Constraint"` `Definitions` block,
  closing `decode → encode → decode` in binary **and** ASCII forms.
  `Definitions` now decodes **every** `PropertyTemplate` per
  `ObjectType` (`ObjectTypeDefinition::templates` +
  `Definitions::template_named`) per the doc §1 one-template-per-kind
  rule — the previous first-template-only read lost every kind after
  the first; the legacy `template` / `template_name` /
  `template_for` surfaces stay on the first template.
  `constraint::template_class_for_kind` implements the doc §1 class
  naming pattern (`"Single Chain IK"` →
  `FbxConstraintSingleChainIK`). `MarkerSet` is deliberately **not**
  implemented: doc §5 establishes there is no such FBX object class
  (the token only occurs inside MotionBuilder blind-data strings).

- Round 439 — **encoder `Definitions` template gap closed** with the
  bodies staged by `docs/3d/fbx/fbx-property-templates.md` §3
  (transcriptions cross-checked record-for-record against the doc):
  `Texture` → `FbxFileTexture` (16 records, §3.1), `Video` →
  `FbxVideo` (20 records, §3.2), `AnimationCurveNode` →
  `FbxAnimCurveNode` (the single value-less `d` Compound, §3.3), and
  `NodeAttribute` → the 106-record `FbxCamera` body (§3.5) —
  emitted exactly when every `NodeAttribute` in the document is a
  `"Camera"`, per the §2 rule 2 concrete-class /
  no-template-on-mixture producer behaviour. `Deformer` / `Pose` /
  `AnimationCurve` stay count-only **by rule** (§2 rule 1: the
  corresponding classes declare no FBX properties, so no producer
  ever emits a template — previously described as a staging gap).
  Residual per doc §5: `FbxSkeleton` / `FbxNull` /
  `FbxBlendShapeChannel` bodies are unobserved on the wire.

- Round 439 — **staged-corpus validation suite + two decode gaps it
  exposed.** New docs-fixture tests (skip-cleanly-when-absent; the
  corpus stays in the docs repo) covering the freshly staged
  `box-binary-v7500.fbx` (64-bit node records; footer id matching
  the `fbx-binary-properties70.md` §2a table; typed-tree re-encode
  closure raw and re-deflated) and the
  `cubes-pivots-ascii-v7500.fbx` §1.1 differential pair (the pivot
  block composes to identity on the doc's named cube — `Soff +
  (I−S)·Sp = 0` verified at 1e-12, composed transform equal to the
  authored `Lcl` triple and to the pivot-free export's counterpart),
  plus per-fixture §4a axis decoding, typed-tree round-trip and
  full-decode sweeps across all seven staged files. Landing the
  sweep surfaced and fixed two gaps:
  - the **`c` (raw-byte) array type code** — part of the documented
    alphabet (`docs/3d/fbx/README.md`), element width pinned from
    the staged v7500 thumbnail `ImageData` bytes (ArrayLength ==
    decompressed byte count) — now decodes to the new
    `FbxProperty::ByteArray` and re-encodes through the binary
    writer (binary-only, like `R`: the ASCII writer reports it
    cleanly as unrepresentable);
  - the ASCII **comma-continuation** form — the SDK writes
    embedded-media records as `Content: ,` with the (large, base64)
    quoted string on the following line; after an explicit comma the
    value list now continues across newlines, so SDK-written
    embedded-texture ASCII files parse.

- Round 436 — **full node-transform chain composition on decode.**
  The freshly staged `docs/3d/fbx/fbx-node-transform-chain.md` §1
  documents the local-transform product
  `T · Roff · Rp · Rpre · R · Rpost⁻¹ · Rp⁻¹ · Soff · Sp · S · Sp⁻¹`
  and the §3 `RotationOrder` table, so the reduced-chain guard is
  gone: every `Model`'s pivots / offsets / Pre-/PostRotation /
  `RotationOrder` now compose **exactly** into the node's
  `Transform::Trs` via the closed form
  `t = T + Roff + Rp + Q·(Soff + Sp − Rp − S∘Sp)`,
  `Q = Rpre · R(order) · Rpost⁻¹`, `s = S` (no matrix
  decomposition; verified in-tree against the literal 11-factor
  matrix product for all seven orders). New public surface:
  `node_transform::{RotationOrder, TransformChain, euler_to_quat,
  geometric_transform}`. Non-trivial chains additionally surface
  their raw authored components on `Node::extras` (`fbx:lcl_*`,
  `fbx:rotation_offset` / `fbx:rotation_pivot` / `fbx:pre_rotation` /
  `fbx:post_rotation` / `fbx:scaling_offset` / `fbx:scaling_pivot`,
  `fbx:rotation_order`) for lossless re-encode. The doc §2
  non-inheriting geometric TRS surfaces on `fbx:geometric_*` extras
  (never composed into the node transform — it applies to the node's
  own mesh only) with `node_transform::geometric_transform` rebuilding
  the `OT · OR · OS` product; a non-default `InheritType` surfaces
  raw on `fbx:inherit_type` (its per-type formula is the doc's §4
  open item). `RotationOrder = 6` (`SphericXYZ`) builds its rest
  matrix as XYZ per the doc while keeping the raw enum recoverable;
  only an enum int **outside** the documented `0..=6` table now
  leaves a node at identity with the
  `fbx:transform_incomplete = "rotation_order_unrecognized"` marker
  (previously any non-trivial pivot / offset / pre-post-rotation /
  non-XYZ order did).

- Round 436 — **node-transform-chain synthesis on encode.** The
  encoder mirrors the decode-side chain: a node carrying the
  `fbx:lcl_*` chain extras re-emits the **authored** `Lcl` triple
  from the extras (never from the composed `Node::transform`, which
  would double-apply the pivot terms) plus every surfaced extension
  record with its documented shape — `Vector3D` triples for
  `RotationOffset` / `RotationPivot` / `PreRotation` /
  `PostRotation` / `ScalingOffset` / `ScalingPivot` and the doc §2
  `GeometricTranslation` / `GeometricRotation` / `GeometricScaling`,
  `enum` ints for `RotationOrder` / `InheritType`. Nodes without
  chain extras keep the plain `Transform::Trs` → `Lcl` decompose
  path. `decode → encode → decode` now preserves both the composed
  transform and the raw authored chain in binary and ASCII forms
  (round-trip-tested, including a no-double-application guard and a
  hand-built `Scene3D` synthesis case).

- Round 436 — **animated transform-chain composition.** Animation
  channels bound to a Model whose chain carries extensions (pivots /
  offsets / Pre-/PostRotation / non-XYZ `RotationOrder`) are now
  composed through the doc §1 product per merged keyframe: the
  rotation channel is `Rpre · R(t) · Rpost⁻¹` in the Model's rotation
  order, and the translation channel picks up the pivot swing
  `T(t) + Roff + Rp + Q(t)·(Soff + Sp − Rp − S(t)∘Sp)` (unanimated
  properties hold their static `Lcl` values; successive quaternion
  keys are sign-aligned onto the short arc). Trivial chains keep the
  independent per-property fast path with identical output. New
  public helper `node_transform::model_chains` resolves every
  Model's template-resolved `TransformChain` by FBX id.

- Round 436 — **chain-aware animation re-encode (de-composition).**
  The animation writer inverts the decode-side composition for
  chain-bearing nodes: per union-grid keyframe the composed channel
  samples are pushed back through the inverse closed form
  (`R = Rpre⁻¹·Q·Rpost`, Euler-extracted in the Model's rotation
  order via the new `node_transform::quat_to_euler` — exact inverse
  of `euler_to_quat` for all seven orders incl. gimbal poses —
  and `T = t − Roff − Rp − Q·(Soff + Sp − Rp − S∘Sp)` via the new
  `TransformChain::decompose_sample`), so the emitted curves carry
  the **authored** `Lcl` values. Without this, the re-encoded Model
  (which regains its pivot records) would double-apply the chain on
  the next decode. Euler curve keys are ±360°-unwrapped for
  continuity; `node_transform::chain_from_extras` rebuilds the
  authored chain from a node's `fbx:*` extras.
  `decode → encode → decode` of an animated pivot chain is
  round-trip-tested (composed channels and rest transform equal, no
  double application).

### Fixed

- Round 436 — **component-subset animation curves no longer drop.**
  A `Lcl` channel whose exporter animated only the Y and/or Z
  component (no `d|X` curve) previously produced **no** channel at
  all — the merger required X. All component subsets now merge onto
  the union grid with absent components sampling as `0.0` (the
  existing missing-component convention).

- Round 433 — **`C` boolean token bytes.** The staged
  box-binary-v7400.fbx fixture stores its only `C` property
  (`Shading`, whose ASCII counterpart is the bare `Shading: T` true
  token) as the ASCII token byte `T` (0x54) — the Gessler LSB rule
  alone misread it as **false**. The reader now treats the `T` token
  byte as true (LSB otherwise, so `F` / 0x00 stay false and the plain
  0x01 form stays true), and the writer canon follows the observed
  SDK byte: `T` for true, `F` for false (previously 0x01 / 0x00,
  which the parser still accepts).

- Round 433 — **`IndexToDirect` without an index sub-record.** The
  fixture's SDK-written `LayerElementColor` declares `ByVertice` /
  `IndexToDirect` yet carries only the `Colors` d-array (one RGBA per
  shared vertex — exactly the `Direct` layout). The layer resolver
  previously errored (`"no Index sub-record"`); the observed semantics
  are identity indexing, so it now resolves like `Direct`. This
  unblocks full-scene decode of the staged binary fixture.

### Changed

- Round 398 — **deflate backend migrated `miniz_oxide` → `compcol`.**
  The FBX array-property `Encoding == 1` zlib path (both inflate on the
  read side and deflate on the write side) now runs through `compcol`
  (Karpelès Lab's workspace-standard compression collection, `zlib`
  feature), matching oxideav-png / oxideav-pdf / oxideav-mov. The
  decoder uses the bounded `decompress_to_vec_capped` variant capped at
  the array's known post-inflate size, so a corrupt/hostile
  `CompressedLength` can no longer expand into a decompression bomb.
  `WriterOptions::compression_level` is now clamped into compcol's
  `1..=9` range (was `0..=10`). Round-trips through
  `binary::parse` are unchanged; on-disk compressed bytes are not
  byte-identical to the previous backend (never a documented guarantee).

### Added

- Round 433 — **Binary footer decode (`binary::parse_footer` /
  `FbxFooter` / `FOOTER_TRAILER`).** The trailing footer block the
  Gessler writeup leaves as *"unknown contents"* is now observer-derived
  from the staged `docs/3d/fbx/fixtures/box-binary-v7400.fbx` bytes
  (the final 176 bytes past the record-tree walk end): top-level NULL
  record, a 16-byte per-file id (opaque; derivation undocumented),
  zero padding to the next 16-byte file-offset boundary, 4 zero bytes,
  a uint32 LE echo of the header version, 120 zero bytes, and a
  constant 16-byte trailer signature ending exactly at EOF.
  `parse_footer` is a separate tolerant entry point (returns
  `Option<FbxFooter>`; malformed / absent tails are `None`, never an
  error), so the `FbxDocument` record-tree surface is unchanged.
  `FbxFooter::id_hex` / `id_from_hex` convert the id to/from the
  32-char hex form used for extras threading.

- Round 433 — **Model prop2 subtype round-trip.** A non-`"Mesh"`
  Model subtype discriminator (`fbx-binary-properties70.md` §6 —
  `"LimbNode"` / `"Null"` / `"Light"` / `"Camera"` / `"Root"`)
  surfaces on `Node::extras["fbx:model_subtype"]` and is re-emitted
  as the Model element's prop2, instead of every re-encoded Model
  collapsing to `"Mesh"`.

- Round 433 — **Top-level provenance round-trip (`FileId` /
  `CreationTime` / `Creator`).** The v7400-layout top-level siblings
  of `FBXHeaderExtension` observed in the staged binary fixture
  (`FileId` 16-byte `R` blob per `fbx-binary-properties70.md` §3c,
  `CreationTime` / `Creator` string leaves) surface on
  `Scene3D::extras["fbx:file_id"]` (hex) /
  `["fbx:file_creation_time"]` / `["fbx:file_creator"]`, and the
  encoder re-emits all three in the fixture-observed top-level order.
  Keys are distinct from the `FBXHeaderExtension`-body `fbx:creator` /
  `fbx:creation_time` surfaces.

- Round 433 — **`Shading` / `Culling` Model-leaf round-trip.** The
  §7c trailing Model-body leaves (`fbx-ascii-grammar.md`: *"A `Model`
  body holds ... trailing leaves like `Shading: T` and
  `Culling: "CullingOff"`"*) now decode onto
  `Node::extras["fbx:shading"]` (bool) / `["fbx:culling"]` (string)
  and are re-emitted by the encoder, closing their Scene3D round trip
  in both binary and ASCII forms. Nodes without the extras emit
  neither leaf.

- Round 433 — **Bind-pose re-emission (`Pose : "BindPose"`).** The
  encoder now closes the Pose round trip: every scene-graph node
  carrying the decode-side `extras["fbx:bind_pose"]` world matrix
  (16-element row-major JSON array, per `crate::pose`) contributes a
  `PoseNode { Node : i64, Matrix : d[16] }` pair to a single emitted
  `Pose` element (object triple `(uid, "BindPose\x00\x01Pose",
  "BindPose")`). The derived `fbx:bind_pose_parent_local` extras are
  not emitted — decode recomputes them from the world matrices + the
  scene-graph parent map. Wrong-arity extras are skipped; scenes
  without bind poses emit no Pose element. Round-trip-tested through
  both the binary and ASCII forms.

- Round 433 — **Footer id threading through `Scene3D`.** `FbxDecoder`
  surfaces a decoded binary file's footer id on
  `Scene3D::extras["fbx:footer_id"]` (32-char hex); `FbxEncoder`
  (binary form) carries it back into the trailing footer block, with
  an explicit non-zero `WriterOptions::footer_id` taking precedence.
  The id survives the full decode → encode → decode loop; ASCII I/O
  is unaffected (the text form has no footer construct).

- Round 433 — **Binary footer emission + empty-body canon.**
  `write_document` now terminates its output with the observer-derived
  footer block by default (all-zero id; the version echo + alignment
  padding + trailer signature are computed). `WriterOptions::footer_id`
  carries a captured per-file id for byte-faithful re-encodes;
  `WriterOptions::emit_footer(false)` restores the historical
  footer-less output. Additionally the writer now emits an explicit
  empty nested list (NULL record only) for nodes with neither
  properties nor children — the form the staged fixture's `References`
  record demonstrates with no counterexample — which, together with the
  footer id, makes whole-file byte-faithful re-encoding possible.
  Byte-size note: the default-output figures in docs/tests grew by the
  footer block (e.g. the 32×32 quad-grid measurement is now raw 40 512
  / deflated 8 496 bytes).

- Round 413 — **`Documents` section decode.** Per the
  `docs/3d/fbx/fbx-ascii-grammar.md` §7 top-level section list + the
  staged cubes-ascii-v7500.fbx fixture body, the new
  `documents` module surfaces the document catalogue onto
  `Scene3D::extras`: `["fbx:documents"]` (one
  `{ name, subtype, active_anim_stack? }` JSON object per `Document`
  record) and `["fbx:active_anim_stack"]` (the first document's
  `ActiveAnimStackName` — the join key equal to the `AnimationStack`
  display name / the `Takes` `Current` name). Document / `RootNode`
  UIDs are not surfaced (they index the source file's private object
  arena). Convenience readers `documents_from_extras` /
  `active_anim_stack_from_extras`.

- Round 413 — **`Documents` + `References` emission.** The `Scene3D`
  encoder now writes the two §7 sections sitting between
  `GlobalSettings` and `Definitions`: the document catalogue
  re-renders from the round-tripped extras (else a single default
  `"Scene"` document with `SourceObject`, an `ActiveAnimStackName`
  resolved via `fbx:active_anim_stack` → `fbx:current_take` → the
  first animation's name, and the `RootNode: 0` implicit-root
  sentinel), plus the observed-empty `References` section, so the
  full §7 section set survives a decode → encode → decode cycle.

- Round 413 — **`Definitions` census + `PropertyTemplate` synthesis.**
  The §7b `Count` / per-class `ObjectType` blocks are now derived
  from the actually-emitted `Objects` tree (previously only
  Geometry / Model / Material were tallied — Texture, Video,
  NodeAttribute, Deformer, and the four animation classes were
  missing from the census), with `GlobalSettings` participating as
  in the fixture (`Count: 13` = 1 + 12 objects). The five
  fixture-staged class templates are re-emitted verbatim as default
  `Properties70` sets (`FbxAnimStack` / `FbxAnimLayer` / `FbxMesh` /
  `FbxSurfaceLambert` / `FbxNode`); unstaged classes stay
  count-only. End-to-end, a re-decoded material without its own
  `ShadingModel` record now resolves the template's `"Lambert"`
  through the `with_template_defaults` overlay.

### Fixed

- Round 413 — **Hostile-input hardening (both front-ends).** Three
  crafted-input aborts in the binary Node Record reader are now clean
  `Err`s: a truncated `Y` (i16) scalar panicked on a direct index
  (new bounds-checked `read_i16`); a hostile `NumProperties`
  (u32::MAX) drove `Vec::with_capacity` into a multi-GiB allocation
  request (capacity now clamped by `PropertyListLen / 2` and the
  bytes actually remaining); and ~14-bytes-per-level nesting bombs
  overflowed the recursive reader's stack (new
  `binary::MAX_NODE_DEPTH = 128`). The ASCII parser's mutually
  recursive `parse_node` / `parse_body` now enforces the same depth
  limit (repeated `A: {` lines were a ~5-bytes-per-level stack
  bomb). Locked in by deterministic fixed-seed fuzz sweeps
  (truncation / byte-mutation / chunk-splice / random-tail /
  generative write→parse closure) over four corpus families.

- Round 407 — **`Edges` array + `LayerElementSmoothing` decode.** Per
  the freshly staged `docs/3d/fbx/fbx-edges-smoothing-layer.md`
  (ask #220), the `Geometry`-level `Edges` array is now decoded: each
  value indexes `PolygonVertexIndex` naming a unique edge's start
  corner, the second endpoint being the next corner within the same
  polygon (wrapping at the polygon's negative closing corner). The
  decoded undirected shared-vertex pairs surface on
  `Primitive::extras["fbx:edges"]` (flat `[a0,b0,…]`, indices into
  `fbx:shared_positions`). `LayerElementSmoothing` is branched on its
  `MappingInformationType`: `ByEdge` (one hard/soft flag per unique
  edge, `0` = hard) surfaces the raw flags on `fbx:edge_smoothing`
  and resolves them to a per-corner buffer on `fbx:smoothing` (each
  corner carries the flag of the polygon edge starting at its
  `PolygonVertexIndex` slot, matched by undirected vertex pair so an
  edge shared by two polygons binds both traversal directions);
  `ByPolygon` (one smoothing-group bitmask per polygon) broadcasts
  per corner onto `fbx:smoothing`. `fbx:smoothing_mapping` records
  which form the source used. Per the doc's §4c recipe, a `ByEdge`
  layer with no `Edges` array yields no smoothing buffer, ByEdge /
  ByPolygon length mismatches error, and any other mapping or
  reference mode is never mis-attributed as smoothing. The decode of
  the staged `cubes-ascii-v7500.fbx` fixture is pinned test-side to
  the doc's §2 hand-worked 12-edge cube table, and the fixture's
  384-edge smooth-preview cube must decode to 384 distinct
  undirected edges.

- Round 407 — **`Edges` + `LayerElementSmoothing` re-emission.** The
  scene writer round-trips the smoothing extras: a
  `fbx:smoothing_mapping == "ByEdge"` per-corner buffer emits an
  `Edges` identity enumeration (`0..corner_count` — the writer's
  disconnected-triangle layout makes every corner start a unique
  edge) plus a `ByEdge`/`Direct` `LayerElementSmoothing` whose
  per-edge array is the per-corner flags verbatim; `"ByPolygon"`
  emits one smoothing-group bitmask per emitted triangle-polygon
  (corner `3t` speaks for the triangle, the
  `fbx:face_material_slots` convention). A `fbx:edges` key without a
  usable smoothing layer still emits the `Edges` enumeration. New
  round-trip tests cover ByEdge (binary + ASCII forms), ByPolygon,
  and a full fixture decode→encode→decode pass asserting every
  primitive's per-corner smoothing buffer and mapping tag survive
  re-encoding (the source edge *count* legitimately changes — the
  per-corner layout un-shares polygon-shared edges — but per-corner
  hardness is the invariant).

- Round 398 — **32-bit vs 64-bit offset-width parity tests.** Two new
  `encoder_roundtrip` tests encode the same normals+UV quad at version
  `7400` (32-bit `EndOffset`/`NumProperties`/`PropertyListLen` Node
  Record layout) and `7700` (those three widen to u64) and assert the
  decoded positions / normals / UVs are identical across both layouts —
  once uncompressed and once with array deflate (`Encoding == 1`)
  enabled, exercising the compressed-array path under both widths.

- Round 398 — **`ByPolygon` + `AllSame` LayerElement mapping modes.**
  The `LayerElementNormal` / `LayerElementUV` / `LayerElementColor` /
  `LayerElementTangent` / `LayerElementBinormal` pullers previously
  flattened only `ByPolygonVertex` and `ByVertex` (`ByVertice`)
  mapping modes, deferring `ByPolygon` (per-source-polygon / flat
  attributes) and `AllSame` (one value for the whole mesh). Both are
  now flattened per `docs/3d/fbx/fbx-binary-properties70.md` §6.4:
  `ByPolygon` keys the data array by the source polygon each triangle
  was fanned from (`tri_polygon_index`), `AllSame` broadcasts element
  0 to every corner. Both `Direct` and `IndexToDirect`
  `ReferenceInformationType` are honoured for the new modes. A single
  shared `resolve_layer_indices` helper now backs all four
  scalar/vec2/vec3/vec4 pullers, so the mapping/reference matrix is
  resolved identically across every attribute arity. Genuinely
  un-flattenable modes (`ByEdge` — needs an edge table the mesh does
  not carry) still surface no per-corner buffer rather than
  mis-attribute the payload. New `synthetic_multi_normal` tests cover
  `ByPolygon`/`Direct`, `ByPolygon`/`IndexToDirect`, and `AllSame`, plus
  a `decode → encode → decode` round-trip proving the flattened
  per-corner `ByPolygon` normals survive re-encoding (the encoder emits
  the equivalent `ByPolygonVertex` per-corner form).

- Round 384 — **encoder round-trip parity drive.** Seven encoder
  surfaces the round-377 `Scene3D` → FBX encoder deferred now survive
  a full `decode → encode → decode` cycle:
  - **Multi-UV / vertex colours / tangents** — one `LayerElementUV`
    per `Primitive::uvs` set (TypedIndex-discriminated per
    `docs/3d/fbx/fbx-binary-properties70.md` §6 point 4), one
    `LayerElementColor` per `Primitive::colors` set (RGBA `Colors`
    `d`-array), and a `LayerElementTangent` carrying the canonical
    glTF-style slot as the FBX `Tangents` xyz + `TangentsW`
    handedness split. Indexed primitives expand every set through
    the index buffer. New `SceneEncodeOptions::emit_colors` /
    `emit_tangents` knobs (default on).
  - **Multi-material slot tables** — `Material -> Model` OO
    connections emitted in slot order from
    `extras["fbx:material_slots"]` + the `LayerElementMaterial`
    `ByPolygon` / `IndexToDirect` per-polygon `Materials` array
    re-emitted from `extras["fbx:face_material_slots"]`.
  - **Skin deformers** — new `deformer_writer` module:
    `Deformer{Skin}` OO → Geometry + one `Deformer{Cluster}` per
    skeleton joint (`Cluster -> Skin` connection order defines the
    decode-side joint index, so it follows `Skeleton::joints` order);
    per-cluster `Indexes` / `Weights` rebuilt from the per-corner
    top-4 buffers (shared-vertex index == corner index under the
    identity `PolygonVertexIndex`); bind matrices written as
    `Transform` = inverse-bind + `TransformLink` = identity so the
    decode-side `inverse(TransformLink) * Transform` composition
    reproduces the authored inverse-binds **exactly** (no float
    inversion in either direction).
  - **Blend shapes + morph-weight animation** —
    `Deformer{BlendShape}` + `BlendShapeChannel` + `Geometry{Shape}`
    (sparse `Indexes` + `Vertices` position deltas + optional
    `Normals` deltas, one shared index set) per morph target;
    `anim_writer` now emits MorphWeights (Scalar) channels as an
    `AnimationCurveNode` OP-connected to the node's first
    `BlendShapeChannel` under `DeformPercent` with a single
    `d|DeformPercent` curve. Documented lossy edge: `Mesh::weights`
    static per-target weights have no FBX read-back home (the
    decode side initialises them to `0.0`).
  - **Lights / Cameras** — one `NodeAttribute` (subtype `"Light"` /
    `"Camera"` per docs §6) per bound node, OO-connected to the
    owning `Model`: `LightType` recovered from the typed variant
    (the Area / Volume collapse undone via `fbx:light_type`),
    `Intensity` ×100, `range` → `DecayType` + `DecayStart`, Spot
    half-cone radians → full-cone degrees, `CastShadows`;
    `CameraProjectionType` + `FieldOfViewY` / `NearPlane` /
    `FarPlane` / aspect pair (authored resolution from
    `fbx:camera_resolution`) / `OrthoZoom` = `ymag`.
  - **Takes + `FBXHeaderExtension` metadata** — §7e `Takes`
    (`Current` + per-take `FileName` / `LocalTime` / `ReferenceTime`
    two-`L` KTime pairs, i64-exact) re-rendered from `fbx:takes` /
    `fbx:current_take`; §7a `FBXHeaderVersion` / `Creator` /
    `CreationTimeStamp` (re-parsed from the composed
    `YYYY-MM-DDThh:mm:ss.mmm` stamp) / `SceneInfo` `MetaData` +
    `Original|Application*` / `DocumentUrl` KString provenance
    re-rendered from the `fbx:*` extras.
  - **GlobalSettings parity + kind markers** — the full decode-side
    recognised-name set re-emitted (`OriginalUpAxis*` /
    `CurrentTimeMarker` ints, `TimeMode` / `TimeProtocol` /
    `SnapOnFrameMode` as `enum`-typeName records, `TimeSpanStart` /
    `TimeSpanStop` as i64-exact `KTime` `L` records,
    `OriginalUnitScaleFactor` / `CustomFrameRate`, `DefaultCamera`,
    `AmbientColor`); a round-tripped **non-canonical**
    `UnitScaleFactor` (e.g. 2.54) now survives verbatim instead of
    collapsing to the `Scene3D::unit` derivation. Nodes tagged
    `fbx:node_attribute_kind` `"LimbNode"` / `"Null"` re-emit their
    `NodeAttribute` marker.
  - **Extra layers / binormals** — single-primitive meshes re-emit
    the extras-borne `fbx:extra_normals` / `fbx:extra_tangents`
    layers and `fbx:binormals` (`LayerElementBinormal`, `Binormals`
    xyz + `BinormalsW` sign), closing the geometry-layer parity gap.
  - 13 new round-trip integration tests (encoder_roundtrip 9 → 22);
    test count 273 → 287. Remaining encoder gaps: full
    node-transform chain (docs gap #1957), Autodesk binary footer
    (docs gap), count-only `Definitions`, multi-primitive
    extras-layer re-emission.

- Round 377 — **`Scene3D` → FBX encoder (`Mesh3DEncoder`).** The
  missing inverse of `scene::build_scene`. The new `scene_writer`
  module builds a fresh `FbxDocument` node tree (`FBXHeaderExtension` +
  `GlobalSettings` + `Definitions` + `Objects` + `Connections`) from an
  `oxideav_mesh3d::Scene3D`, and the new `encoder::FbxEncoder` wires it
  to `write_document` (binary) / `write_ascii_document` (ASCII) behind
  the `Mesh3DEncoder` trait. `register()` now registers the encoder
  factory alongside the decoder.
  - **Geometry** — one `Geometry` per mesh: per-corner `Vertices` +
    sequential-triangle `PolygonVertexIndex` (last corner bit-NOT'd per
    `docs/3d/fbx/fbx-binary-properties70.md` §6), with optional
    `LayerElementNormal` / `LayerElementUV` (`ByPolygonVertex` /
    `Direct`, the mapping `crate::geometry` flattens 1:1). Indexed
    primitives expand through their index buffer; positions round-trip
    exactly.
  - **Models** — one `Model` per node with `Lcl Translation` /
    `Lcl Rotation` (XYZ-Euler degrees, the inverse of
    `animation::euler_xyz_to_quat`) / `Lcl Scaling` P-records (only
    non-default components emitted). `Transform::Matrix` nodes are
    decomposed to TRS first.
  - **Materials / Textures** — `Material` per material (`DiffuseColor` ×
    `DiffuseFactor`, `Opacity`, `EmissiveColor` × `EmissiveFactor`,
    `ReflectionFactor` P-records); `Texture` (+ backing `Video` with a
    `Video.Content` R-blob for embedded `AssetSource` bytes) per
    material texture slot, with the `Texture -> Material(prop_name)` OP
    connection (`DiffuseColor` / `NormalMap` / `EmissiveColor` /
    `Maya|TEX_metallic_map` / `AmbientOcclusion`).
  - **GlobalSettings** — `UnitScaleFactor` derived from `Scene3D::unit`
    (Centimetres → 100 / Metres → 1) + axis `int` P-records re-emitted
    from round-tripped `fbx:*` extras, so the scene unit + axis
    convention survive a decode→encode→decode cycle.
  - **Animations** — `anim_writer` emits one `AnimationStack` /
    `AnimationLayer` per `Animation` plus per-channel
    `AnimationCurveNode` + per-axis `AnimationCurve` records and the
    full OO/OP `Connections` chain. Translation / Scale split into
    `d|X` / `d|Y` / `d|Z`; Rotation quaternions convert to XYZ-Euler
    degrees per keyframe; `KeyTime` written as KTime ticks. MorphWeight
    channels are deferred (needs `BlendShapeChannel` / `DeformPercent`
    deformer synthesis).
  - **Options** — `SceneEncodeOptions` (version / per-layer emission) +
    `FbxEncoder` builders (`form` binary/ASCII, `version`,
    `compress_arrays_at` for zlib-deflated arrays). Full
    `Scene3D → encode → decode → Scene3D` round-trip tests cover
    geometry / normals / UVs / hierarchy / materials / external +
    embedded textures / unit / axis / translation + rotation animation
    / deflate.
  - **Still lossy / deferred** — the full FBX node-transform chain
    (pivots / pre-post-rotation / `RotationOrder`) is *not* synthesised
    (the encoder emits the reduced `T * R(XYZ) * S` form only, matching
    the decode-side `docs/3d/fbx/` gap #1957); skin / blend-shape
    deformers, multi-UV-set / multi-material slot tables, and the
    Autodesk binary footer are encoder follow-ups.
- Round 367 — **static `Model` node local-transform decode.** The
  scene walker created one `oxideav_mesh3d::Node` per FBX `Model` but
  left every node at `Transform::identity`, so an authored placement
  (the cubes fixture's four meshes each sit at a distinct translation /
  scale) collapsed to the origin. The new `node_transform` module
  resolves each `Model`'s `Properties70` against the
  `ObjectType: "Model"` `PropertyTemplate` defaults (the same
  template-resolution path `crate::material` uses, so an
  exporter-omitted `Lcl Scaling` decodes to the template's `1,1,1`
  exactly like an explicit record) and pulls the three transform
  P-records documented in `docs/3d/fbx/fbx-ascii-grammar.md` §8 —
  `Lcl Translation`, `Lcl Rotation` (XYZ Euler degrees, via the
  existing `animation::euler_xyz_to_quat`), `Lcl Scaling` — into the
  node's local `Transform::Trs` (build order `T * R * S`, matching
  mesh3d's `Trs::to_matrix`). Runs before the deformer / animation
  passes so an animated node starts from its authored rest transform.
  - **Reduced-chain guard.** FBX's full node-transform chain also
    composes rotation/scaling pivots + offsets, a `PreRotation` /
    `PostRotation` pair, and a `RotationOrder` enum selecting the Euler
    axis order. That product's *composition order* and the
    `RotationOrder` int → axis-order table are not in the staged
    `docs/3d/fbx/` references, so the reduced `T * R(XYZ) * S` form is
    applied **only** when the chain provably reduces to it (every
    pivot / offset zero, pre/post-rotation zero, `RotationOrder == 0`
    XYZ — the fixture's case and the common authored case). When any
    extension record is non-trivial the node stays at identity and the
    raw `Lcl` components + a `Node::extras["fbx:transform_incomplete"]`
    reason marker (`rotation_order` / `pre_rotation` / `post_rotation`
    / `pivot_offset`) are surfaced so the lossy reduction is detectable
    and the authored values recoverable, pending a docs-staging round.
  - 8 new `node_transform` unit tests (pure TRS, missing-record
    identity defaults, 90°-about-X quaternion, each
    non-trivial-extension → Incomplete branch, all-zero extension
    records still reduce to TRS) + 1 cubes-ascii-v7500.fbx end-to-end
    integration test asserting `Cube3`'s node carries translation
    (-1.067, 0.998, 9.390) / scale (10,10,10) and that no fixture node
    is marked incomplete + 1 binary-front-end synthetic
    (`tests/synthetic_node_transform.rs`: a `Placed` Model with
    `Lcl Translation` / `Lcl Rotation` 90°-about-X / `Lcl Scaling`
    reduces to a non-identity `Trs`, and a `Pivoted` Model with a
    non-zero `PreRotation` stays at identity with the
    `fbx:transform_incomplete = "pre_rotation"` marker + raw-`Lcl`
    extras). Test count: 201 → 209 unit (+8), integration +2.
  - DOCS-GAP: the full FBX node-transform chain composition order +
    the `RotationOrder` enum-int → Euler-axis-order table are not in
    `docs/3d/fbx/`. Closing them unblocks pivot / pre-post-rotation /
    non-XYZ-order meshes (currently surfaced as `Incomplete`).

### Changed

- Round 363 — **clean-room provenance scrub.** All references to a
  third-party FBX parser — its now-removed staged documentation
  paths and its C struct / enum / field symbol names — were removed
  from `src/`, `tests/`, `README.md`, and the historical changelog
  entries, repointing every citation at the sanctioned clean-room
  references (`docs/3d/fbx/fbx-binary-properties70.md` §1–§7 and
  `docs/3d/fbx/fbx-ascii-grammar.md`) or describing the FBX-format
  fact neutrally. Per the `docs/3d/fbx/` GAP-TRACKER provenance
  decision (the staged third-party tree was purged because a
  clean-room target's own project documentation taints the
  reimplementation), this closes the GAP-TRACKER follow-up to scrub
  `src/` comments that name third-party-parser C symbols. Behaviour
  is unchanged — every change is comment / doc
  text; all 240 tests still pass. The clean-room negative-affirmation
  statements (confirming the third-party C source was *not* read) are
  retained as provenance language. Verbatim quotes from the removed docs
  (e.g. the light-intensity 0.01x scale note, the bind-pose
  world-transform note) were paraphrased into neutral FBX-format
  descriptions.

### Added

- Round 335 — **`FBXHeaderExtension` authoring-metadata decode.**
  `docs/3d/fbx/fbx-ascii-grammar.md` §7a documents the first top-level
  §7 section, `FBXHeaderExtension`, as the file's authoring provenance:
  a `Creator` string, a `CreationTimeStamp` sub-node of
  `Year`/`Month`/`Day`/`Hour`/`Minute`/`Second`/`Millisecond` integer
  leaves, and a §7c-shaped `SceneInfo` object whose body holds the
  document `MetaData` block (`Title`/`Subject`/`Author`/`Keywords`/
  `Revision`/`Comment`) and a `Properties70` of `Original|*` /
  `LastSaved|*` application provenance. The section was previously
  parsed into the `FbxDocument` tree but never surfaced. The new
  `header_info` module decodes it onto `Scene3D::extras`:
  `extras["fbx:creator"]`, `["fbx:header_version"]`,
  `["fbx:creation_time"]` (the stamp composed into an
  `YYYY-MM-DDThh:mm:ss.mmm` string), `["fbx:meta_*"]` (one key per
  non-empty `MetaData` field — empty SDK-default fields are skipped),
  and `["fbx:application_name"]` / `["fbx:application_vendor"]` /
  `["fbx:application_version"]` / `["fbx:document_url"]` from the
  `Original|*` creating-application set. Existing extras keys are
  preserved (insert-if-vacant). One walker covers both front-ends (the
  binary form renders the identical node tree per
  `fbx-binary-properties70.md` §4/§5). Validated end-to-end against the
  staged `cubes-ascii-v7500.fbx` fixture (Creator, 2019-01-07 timestamp,
  Maya/Autodesk/201800 application provenance) plus seven unit tests.
- Round 322 — **`Takes` section decode.**
  `docs/3d/fbx/fbx-ascii-grammar.md` §7e documents the top-level
  `Takes` node (the last of the §7 ordered sections) as the file's
  animation-take catalogue: a `Current: "<name>"` leaf naming the
  active take plus one `Take: "<name>" { FileName, LocalTime,
  ReferenceTime }` node per take, where `LocalTime` / `ReferenceTime`
  are each the §5 two-integer `start,stop` KTime pair. The section was
  previously parsed into the `FbxDocument` tree but never surfaced. The
  new `takes` module decodes it onto `Scene3D::extras`:
  `extras["fbx:current_take"]` (the active-take name) and
  `extras["fbx:takes"]` (a JSON array of `{ name, file_name?,
  local_time: [start,stop]?, reference_time: [start,stop]? }` per take).
  KTime integers stay i64-exact (the take name joins back to each
  `oxideav_mesh3d::Animation` by display name, since the `Take` name
  equals the `AnimationStack` display name the `animation` module keys
  by). `takes_from_extras` / `current_take_from_extras` read the
  catalogue back off a scene. One walker covers both front-ends (the
  binary form renders the identical node tree). Validated end-to-end
  against the staged `cubes-ascii-v7500.fbx` fixture
  (`Current: "Take 001"` + `Take: "Take 001"` with
  `LocalTime: 1924423250,230930790000`) plus six unit tests
  (current-only block, missing optional leaves, malformed time pair).

- Round 301 — **`LayerElementTangent` / `LayerElementBinormal`
  decode.** `docs/3d/fbx/fbx-binary-properties70.md` §6 point 4
  enumerates `LayerElementTangent` and `LayerElementBinormal` as
  `Geometry` LayerElement sub-discriminators alongside Normal / UV /
  Color / Material; the `docs/3d/fbx/fbx-ascii-grammar.md` §7c worked
  example + the staged `cubes-ascii-v7500.fbx` fixture show the on-disk
  shape (a `Tangents` 3-component `d`-array + a companion `TangentsW`
  per-corner sign `d`-array, and likewise `Binormals` / `BinormalsW`).
  The mesh extractor previously dropped both layer kinds. It now
  populates the canonical `Primitive::tangents` slot (glTF-style
  `[x,y,z,w]` — xyz from `Tangents`, `w` handedness from `TangentsW`
  when present, else `+1.0`) from the first `LayerElementTangent`;
  additional tangent layers ride on
  `Primitive::extras["fbx:extra_tangents"]` (one flattened per-corner
  `[x,y,z,w,…]` buffer each) with `fbx:extra_tangents_typed_index` /
  `fbx:extra_tangents_mapping` metadata, mirroring the
  multi-`LayerElementNormal` surfacing. `oxideav_mesh3d` has no
  first-class binormal slot (the bitangent is reconstructed from the
  tangent `w` sign), so every `LayerElementBinormal` surfaces on
  `Primitive::extras["fbx:binormals"]` (xyz + `BinormalsW` sign) with a
  `fbx:binormals_mapping` companion, keeping the explicitly-authored
  binormal payload recoverable for a consumer that prefers the stored
  bitangent over the reconstructed one. Mapping / reference handling
  (`ByPolygonVertex` / `ByVertex` with optional `IndexToDirect`
  indirection) reuses the round-1 puller. Validated against the
  fixture's tangent / binormal layers + four hand-authored binary
  synthetics.

- Round 289 — **multi-`LayerElementNormal` decode.** A `Geometry`
  node may carry more than one `LayerElementNormal` record, each
  distinguished by its `Layer` / `TypedIndex` integer per
  `docs/3d/fbx/fbx-binary-properties70.md` §6.4 *"LayerElement*
  sub-discriminator (within Geometry)"* (each layer carries its own
  `MappingInformationType` / `ReferenceInformationType`). The mesh
  extractor previously surfaced only the first normal layer and
  dropped the rest; it now resolves every `LayerElementNormal`
  independently, keeps the first flattenable layer as the canonical
  `Primitive::normals` (`oxideav_mesh3d` exposes a single normals
  slot), and surfaces any additional layers on
  `Primitive::extras["fbx:extra_normals"]` (one flattened per-corner
  `[x,y,z,…]` buffer per extra layer) with
  `fbx:extra_normals_typed_index` / `fbx:extra_normals_mapping`
  recording each extra layer's `TypedIndex` and source mapping mode.
  New `tests/synthetic_multi_normal.rs` builds a quad with two
  `LayerElementNormal` records (`ByPolygonVertex` channel 0 +
  `ByVertex` channel 1, distinct `TypedIndex`) and asserts both the
  canonical slot and the extras flattening / metadata.

- Round 280 — **`Definitions` / `PropertyTemplate` decoding +
  template-default resolution.** The top-level `Definitions` section —
  per `docs/3d/fbx/fbx-ascii-grammar.md` §7b, *"`Count` at the top is
  the total object count; each `ObjectType:` block names a class, its
  instance `Count`, and a `PropertyTemplate` holding the default
  `Properties70` for that class"* — was previously round-tripped
  through the `FbxDocument` but never decoded. The new `definitions`
  module surfaces it as a typed `Definitions` value: section
  `Version` / `total_count`, plus one `ObjectTypeDefinition` per class
  (class name, instance count, template name, and the template's
  default property set decoded through the round-191 `PropertyMap`).
  The binary encoding renders the identical node tree (docs
  `fbx-binary-properties70.md` §4 isomorphism note), so one walker
  covers both front-ends. A companion
  `PropertyMap::with_template_defaults` resolves an object's
  *effective* properties (own records overlay the class defaults), and
  the material extractor now applies it: a `Material` element's
  `Properties70` is resolved against the `ObjectType: "Material"`
  template before PBR factor decode, so exporter-omitted class
  defaults (e.g. the cubes fixture's FbxSurfaceLambert
  `DiffuseFactor = 1`) decode the same as explicitly-written records.
  `ShadingModel` precedence keeps instance data ahead of class
  defaults: own P-record > direct-child leaf > template default.
  Fixed alongside: `scene::build_scene`'s no-content fallback no
  longer discards a populated `Scene3D::materials` / `textures` arena
  when the document carries no meshes or nodes. 14 new tests: 9
  `definitions` unit tests (docs-§7b sample shape, count-only class,
  missing section, malformed `ObjectType` skip, last-wins repeat,
  sorted iteration, empty-template-vs-no-template), 2 `PropertyMap`
  overlay tests, 2 synthetic ASCII end-to-end template-resolution
  tests, and 1 cubes-ascii-v7500.fbx fixture test (6 `ObjectType`
  blocks, 17-record FbxSurfaceLambert template,
  instance-override-wins on the decoded scene).

- Round 271 — **`Geometry` non-`Mesh` subtype discriminator.** The
  `docs/3d/fbx/fbx-binary-properties70.md` §6 point 3 enumeration lists
  the `Geometry` prop2 subtype string as the fine class discriminator.
  `"Mesh"` is tessellated by `crate::geometry`; `"Shape"` is consumed
  by the blend-shape path in `crate::deformer`. The remaining §6
  subtypes — `"NurbsCurve"`, `"NurbsSurface"`, `"Boundary"`,
  `"TrimNurbsSurface"`, `"Line"` — have no first-class mesh3d
  tessellation in this crate and were previously dropped entirely by
  the scene walker (no `Mesh`, no node tag). The new `geometry_kind`
  module records the §6 discriminator string verbatim on the owning
  `Model`'s `Node::extras["fbx:geometry_kind"]` via the
  `Geometry -> Model` `OO` connection, so a consumer can detect that a
  non-tessellated NURBS / line geometry exists and what kind it is
  without re-walking the `FbxDocument`. Distinct key from round 235's
  `"fbx:node_attribute_kind"`; the two surfacing passes coexist on the
  same node. Nine unit tests cover each documented subtype, the
  Mesh / Shape exclusions, OO-only wiring, the orphan-geometry skip,
  the unknown-subtype reject, key coexistence, and first-wins
  determinism.

- Round 263 — **`Properties70` flag-discriminating iterators.**
  Surfaces the third parsed-but-otherwise-unused string in every
  `P` record (`PRecord::flags`, prop3 of the docs §4 / §8 grammar).
  The docs alphabet *"`""` (none), `"A"` (animatable), `"U"` (user
  / UI)"* composes freely (observed `"AU"`), so the iterators match
  by character containment rather than full-string equality. Three
  accessors land:
  - `animatable_names()` — every record name whose flags contain
    `'A'`. An animation walker enumerates this surface to find the
    slots eligible for AnimCurve wiring through the `Connections`
    `OP` records.
  - `user_names()` — every record name whose flags contain `'U'`. A
    UI layer enumerates this surface to find the custom attributes
    the artist added in the source DCC (Maya / 3ds Max / Blender).
  - `names_with_flag(char)` — general-purpose escape hatch for any
    flag character the docs §4 / §8 grammar leaves open-ended.
  Five unit tests added covering `'A'`-only, `'U'`-only, composed
  `"AU"` (surfaces in both), the general-purpose escape hatch, and
  the empty-flags exclusion case.
- Round 249 — **`Properties70` `"Compound"` typeName-discriminating
  accessor.** Closes the last typeName from the
  `docs/3d/fbx/fbx-ascii-grammar.md` §8 enumeration that previously
  had no typeName-aware accessor. After round 243 (six triple +
  string accessors) and round 246 (eight scalar accessors), the
  enumeration `int / double / enum / bool / KString / KTime / Number /
  ULongLong / ColorRGB / Color / Vector3D / Vector / Lcl Translation /
  Lcl Rotation / Lcl Scaling / DateTime / object / Compound` is now
  fully covered by typeName-narrow surfaces on top of the generic
  widening accessors. `"Compound"` is the value-less typeName per the
  docs §4 trailing-value rule *"0 (for Compound, and any value-less
  property)"* and the docs §8 ASCII counterpart *"`Compound`
  properties end right after the flags field"*; the binary-doc §4
  worked sample (`P props=4 S"TimeMarker" S"Compound" S"" S""` —
  *"Compound: NO value"*) and the ASCII §8 worked sample (`P:
  "Original", "Compound", "", ""` — *"Compound: no value"*) are
  byte-for-byte equivalent. The new surface:
  - **`PropertyMap::is_compound(name)`** — `true` only when the
    record exists with `type_name == "Compound"` AND the payload is
    the zero-trailing [`PValue::Compound`] shape the docs §4
    trailing-value rule requires. `false` for absent records,
    non-`Compound` typeNames, and malformed Compound records carrying
    a trailing payload.
  - **`PropertyMap::compound_names()`** — iterator over every
    well-formed `"Compound"` record name; useful when a caller wants
    to enumerate the structural / template placeholder slots in a
    `Properties70` block (e.g. to drive a UI that lists compound
    parent keys like `Original` / `LastSaved` before walking the
    sibling `Original|ApplicationName` / `LastSaved|DateTime_GMT`
    keys that share the prefix).
  Disjoint from the round-243 [`PropertyMap::as_object_ref`]: an
  `"object"` slot the exporter wrote with no body lands in
  [`PValue::Compound`] but keeps its `"object"` typeName, so it
  surfaces via [`as_object_ref`] (returning `""`) and never via
  `is_compound` (which only fires when the typeName itself is the
  literal string `"Compound"`).

- Round 246 — **`Properties70` typeName-discriminating scalar
  accessors.** Round 243 closed the triple-typed half of the
  typeName-aware accessor surface (`as_color_rgb` / `as_vector3d` /
  `as_lcl_translation` / `as_lcl_rotation` / `as_lcl_scaling` /
  `as_datetime` / `as_object_ref`). Round 246 closes the matching
  scalar half, so each typeName the docs §8 ASCII-grammar scalar
  enumeration calls out — `int`, `enum`, `bool`, `double`, `Number`,
  `KString`, `KTime`, `ULongLong` — gets its own typeName-narrow
  accessor on top of the existing generic [`PropertyMap::as_f64`] /
  [`as_i32`] / [`as_i64`] / [`as_bool`] / [`as_str`] widening
  surface:
  - **`as_int_typed`** accepts `"int"` typeName only (the
    cubes-ascii-v7500.fbx fixture's GlobalSettings `UpAxis` /
    `UpAxisSign` / `FrontAxis` / `OriginalUpAxis*` records). The
    typeName guard keeps a coincident `"enum"` index or `"bool"`
    flag off the surface even though both wire as `I` per docs §4.
  - **`as_enum`** accepts `"enum"` typeName only (the cubes fixture's
    `TimeMode` / `TimeProtocol` / `SnapOnFrameMode` records; the
    docs §4 sample `TimeMode S"enum" S"" S"" I=0`). Distinguishes a
    true enumeration index from a plain `"int"` slot.
  - **`as_bool_typed`** accepts `"bool"` typeName only (the cubes
    fixture's `Primary Visibility` / `Mute` records; the docs §8
    worked sample `P: "Mute", "bool", "", "",0`). Coerces `Int` /
    `Long` wire payloads via `!= 0` once the typeName check confirms
    the slot is semantically a bool — older exporters mix the wire
    codes per the docs §4 mixed-wire note.
  - **`as_double`** accepts `"double"` typeName only
    (`UnitScaleFactor`, `Opacity`, `OriginalUnitScaleFactor`). Kept
    disjoint from [`Self::as_number`] even though both share the `D`
    wire encoding per docs §4 *"`double`/`Number` → `D`"*.
  - **`as_number`** accepts `"Number"` typeName only (the cubes
    fixture's Material records `DiffuseFactor` / `EmissiveFactor` /
    `Shininess` / `ReflectionFactor` all wire as
    `P: "...", "Number", "", "A", <D>`).
  - **`as_kstring`** accepts `"KString"` typeName only (the cubes
    fixture's `DocumentUrl` / `SrcDocumentUrl` / `currentUVSet` /
    `DefaultCamera` records). Rejects coincident `"DateTime"` and
    `"object"` records so the round-243 [`Self::as_datetime`] /
    [`Self::as_object_ref`] surfaces stay disjoint even though all
    three share the `S` wire encoding.
  - **`as_ktime`** accepts `"KTime"` typeName only with lossless `L`
    (int64) decoding (the cubes fixture's `TimeSpanStart` /
    `TimeSpanStop` GlobalSettings records; the docs §4 sample
    `TimeSpanStop S"KTime" S"Time" S"" L=46_186_158_000`). Widens
    `I` / `Bool` payloads losslessly once the typeName guard fires
    per the docs §4 mixed-wire note, so an older exporter wiring a
    short KTime as `I` still reads back correctly.
  - **`as_ulonglong`** accepts `"ULongLong"` typeName only (the docs
    §8 worked sample `P: "BlendModeBypass", "ULongLong", "", "",0`).
    Same `L`-wire decoding path as `as_ktime` with the matching
    typeName guard.
  Each accessor's `None` return covers three disjoint cases — record
  not present, typeName mismatch, payload-shape mismatch — so a
  caller can use the typed surface as a strict-mode validator
  without re-walking the underlying [`FbxDocument`]. Generic
  widening accessors continue to surface every variant; the typed
  accessors narrow on top.

- Round 243 — **`Properties70` typeName-discriminating accessors.**
  The existing [`PropertyMap::as_vec3`] and [`PropertyMap::as_str`]
  surface every triple-typed and string-typed `P` record
  indiscriminately, but `docs/3d/fbx/fbx-binary-properties70.md` §4
  documents prop1 (the typeName string) as the semantic
  discriminator (*"The typeName / label / flags strings carry the
  semantic type; the leading one-byte code carries the wire type"*).
  This round adds six typeName-aware accessors on top of the existing
  ones so a caller pulling, say, a `Lcl Rotation` triple cannot
  accidentally pick up a `Vector3D` triple sitting under the same
  name from a non-standard exporter:
  - **`as_color_rgb`** accepts `"ColorRGB"` and `"Color"` typeNames
    (the docs §4 worked sample `AmbientColor S"ColorRGB"` and the
    cubes-ascii-v7500.fbx Material records `DiffuseColor S"Color"`).
  - **`as_vector3d`** accepts `"Vector3D"` and `"Vector"` typeNames
    (the cubes fixture's `PreRotation` / `PostRotation` /
    `GeometricTranslation` / `GeometricRotation` / `GeometricScaling`
    records). The ASCII grammar §8 typeName list enumerates both.
  - **`as_lcl_translation`** / **`as_lcl_rotation`** /
    **`as_lcl_scaling`** each require their exact `"Lcl …"`
    typeName. The docs §4 trailing-value table calls out
    `"Lcl Translation"` and `"Lcl Scaling"` explicitly; `"Lcl
    Rotation"` is in the ASCII grammar §8 typeName enumeration
    alongside them.
  - **`as_datetime`** accepts the `"DateTime"` typeName documented
    in the docs §4 *"`KString`/`DateTime` → `S`"* row. The
    cubes-ascii-v7500.fbx fixture's `FBXHeaderExtension` block
    carries the worked sample form `P: "Original|DateTime_GMT",
    "DateTime", "", "", "07/01/2019 16:17:31.730"`; returning the
    raw string body matches the docs' refusal to specify a parsed
    `chrono`-style breakdown, while the typeName guard prevents a
    plain `"KString"` payload from surfacing here unintentionally.
  - **`as_object_ref`** accepts the `"object"` typeName enumerated
    in the ASCII grammar §8 typeName list (distinct from
    `"KString"`). The cubes fixture's `SourceObject` /
    `LookAtProperty` / `UpVectorProperty` records all carry an
    empty body that the decoder lands as `PValue::Compound`; the
    accessor surfaces `""` in that case so the slot's presence is
    still detectable from the property map alone, with the
    resolved object UID living on the corresponding `Connections`
    `OP` record. An exporter wiring the slot with an inline
    string body (e.g. `"Model::SomeNode"`) is also surfaced.
  - **Coverage** — 7 new unit tests in `src/properties70.rs::tests`:
    `as_color_rgb_accepts_colorrgb_and_color_typenames`,
    `as_color_rgb_rejects_non_color_typenames`,
    `as_vector3d_accepts_vector3d_and_vector_typenames`,
    `as_vector3d_rejects_color_and_lcl_typenames`,
    `as_lcl_translation_rotation_scaling_split_by_typename`,
    `as_datetime_accepts_datetime_typename_only`,
    `as_object_ref_accepts_object_typename_with_str_or_compound_body`.
    Test count: 143 → 150 unit (+7), 27 integration unchanged.
  Existing `as_vec3` / `as_str` callers are unaffected — the typed
  accessors narrow on top of the generic ones rather than replacing
  them; the round-191 material decoder, round-207 light/camera
  decoder, round-219 GlobalSettings decoder, and round-235
  NodeAttribute discriminator surfacer all stay as written, since
  they read names whose typeName is unambiguous in the worked
  fixture samples.

  References: `docs/3d/fbx/fbx-binary-properties70.md` §4
  (typeName-to-wire mapping, trailing-value-count table, worked
  GlobalSettings sample including `AmbientColor` / `DefaultCamera`
  / `TimeSpanStop` / `TimeMarker`),
  `docs/3d/fbx/fbx-ascii-grammar.md` §8 (the typeName enumerated
  list `int`, `double`, `enum`, `bool`, `KString`, `KTime`,
  `Number`, `ColorRGB`, `Color`, `Vector3D`, `Vector`, `Compound`,
  `ULongLong`, `DateTime`, `Lcl Translation`, `Lcl Scaling`,
  `object`).

- Round 240 — **`PropertyMap::as_i64` lossless `KTime` / `ULongLong` /
  `Long` accessor.** Per the §4 wire-code table in
  `docs/3d/fbx/fbx-binary-properties70.md`, the `KTime` and
  `ULongLong` typeNames are encoded as the `L` (int64) property code,
  which means their range routinely exceeds f64's safe-integer
  ceiling — the doc's own sample value `TimeSpanStop =
  46_186_158_000` is already past the i32 ceiling, and any `KTime`
  approaching the 2^53 boundary loses precision when round-tripped
  through the existing [`PropertyMap::as_f64`] path. The new
  accessor returns the underlying [`PValue::Long`] verbatim and
  losslessly widens [`PValue::Int`] / [`PValue::Bool`] payloads so
  exporters that wire an otherwise-`KTime` value as `I` (per the
  §4 note about older exporters mixing the integer wire codes for
  some `KTime` / `ULongLong` records) still decode correctly. Non-
  numeric records (`Str` / `Vec3` / `Compound` / `Double` / `Other`)
  return `None` so the caller can fall back without ambiguity.
  - **`globals.rs::ktime_long` refactor.** The previously-private
    helper that handled the same lossless `KTime` pull for
    `TimeSpanStart` / `TimeSpanStop` is now a one-line alias around
    the new public `PropertyMap::as_i64`. The behaviour is unchanged
    (every round-219 `GlobalSettings` test still passes verbatim);
    the change only removes the duplication so future callers
    (e.g. animation `KeyTime` pullers, or any new element that
    surfaces a `ULongLong` flag P-record) don't re-roll a third
    private copy of the same int64 widener.
  - **Coverage** — 4 new unit tests in `src/properties70.rs::tests`:
    `as_i64_preserves_int64_past_f64_safe_range` exercises the
    `2^53 + 1` precision-ceiling case and additionally asserts the
    `as_f64` path drops the low-order bit (documenting why the typed
    accessor is needed); `as_i64_widens_int_and_bool_wire_codes`
    exercises the int32 + bool widening path against `ULongLong` and
    `bool` typeNames; `as_i64_rejects_non_numeric_records` exercises
    the rejection branches for `KString` / `ColorRGB` / `Compound` /
    `double` payloads plus the missing-record `None`;
    `as_i64_handles_negative_ktime` exercises the signed range for
    `TimeSpanStart`-style negative values. The pre-existing
    `decode_ktime_long` unit test also gains an `as_i64`
    cross-check assertion. Test count: 139 → 143 unit (+4),
    27 integration unchanged.
  - References: `docs/3d/fbx/fbx-binary-properties70.md` §3
    (the `L` int64 wire code), §4 (the `KTime` / `ULongLong` →
    `L` typeName-to-wire mapping plus the older-exporter integer
    wire-mixing note), `docs/3d/fbx/fbx-ascii-grammar.md` §5
    (the ASCII counterpart for the same `KTime` typeName).

- Round 235 — **`NodeAttribute` `"LimbNode"` / `"Null"` discriminator
  surfacing.** The §6 ruleset in
  `docs/3d/fbx/fbx-binary-properties70.md` lists `"LimbNode"`
  (skeletal bone) and `"Null"` (locator / empty) as well-known
  `NodeAttribute` subtype discriminators, alongside the typed
  `"Light"` / `"Camera"` ones the round-207 path consumes. The new
  `src/node_attribute.rs` module records the §6 discriminator on the
  owning `Model`'s scene-graph `Node::extras["fbx:node_attribute_kind"]`
  (value = the subtype string verbatim) so downstream consumers can
  distinguish a skeletal-bone Model from a locator Model from a
  plain Mesh Model without re-walking the `FbxDocument`.
  - **Decode path.** `Objects { NodeAttribute }` records whose
    `prop2` subtype string is `"LimbNode"` or `"Null"` are indexed,
    then `Connections { C "OO" }` walks bind each attribute to its
    owning `Model`. The kind tag is written first-wins (so a Model
    with two NodeAttribute children of different kinds keeps the
    first-resolved discriminator deterministically).
  - **Idempotence with round 207.** The light/camera path writes
    `Node::extras["fbx:light_type"]` only for lossy `Area` / `Volume`
    fall-backs; this round writes a distinct key
    (`"fbx:node_attribute_kind"`) so the two surfacing passes never
    collide on the same scene node. Pre-existing `"fbx:light_type"`
    tags are preserved unchanged.
  - **Out of scope (documented in module-level comment).** The
    the skeletal-bone geometry fields (radius / relative length /
    is-root) and the locator/empty extra properties on `LimbNode` /
    `Null` NodeAttributes are decoded fields whose specific FBX
    `P`-record names
    are not enumerated in the staged docs; a follow-up round can add
    them once a bone / empty `Properties70` P-record name table is
    staged. `"Root"` is only documented as a `Model` subtype (not a
    `NodeAttribute` subtype) per §6, so it isn't dispatched here.
  - 7 new unit tests in `src/node_attribute.rs::tests`: LimbNode and
    Null kinds land on owning-Model extras; unknown subtypes don't;
    orphan NodeAttribute (no OO wiring) is a no-op; the light_type
    key coexists with the new kind key without collision; first-kind
    wins on degenerate two-attribute Models; non-`OO` connection
    kinds (`OP` / `PP` / `PO`) don't trigger the tag. 1 new
    integration test in
    `tests/synthetic_node_attribute.rs::limbnode_and_null_node_attributes_round_trip_through_decoder`
    builds an `Objects { LimbNode-attr, Null-attr, Bone1-model,
    Locator1-model }` + `Connections { OO 600→700, OO 601→701 }`
    document, writes it through the round-3 binary writer, then
    decodes it through `FbxDecoder::new().decode()` and asserts the
    two named `Node`s carry `"fbx:node_attribute_kind"` =
    `"LimbNode"` / `"Null"`.
  - Test count: 132 → 139 unit (+7), 26 → 27 integration (+1).

- Round 226 — **bind-pose `bone_to_parent` derivation** (closes the
  round-97 "Pose `bone_to_parent`" entry on the README "Lacks" list).
  - Once `extract_poses` has stashed every `PoseNode { Matrix }`
    world matrix onto its bone's `extras["fbx:bind_pose"]` (round 97)
    and refined every identity-defaulted skeleton inverse-bind, the
    new step builds the scene-graph parent map from
    `scene.nodes[*].children` (back-pointers aren't stored on
    `oxideav_mesh3d::Node`, so the parent index is materialised on
    the fly), then for every posed bone derives
    `bone_to_parent = inverse(parent_bone_to_world) * bone_to_world`
    and writes the result onto the bone's
    `node.extras["fbx:bind_pose_parent_local"]` (16-double row-major
    JSON array, mirroring the existing `fbx:bind_pose` shape).
  - **Implicit-root convention** — a posed bone whose scene-graph
    parent has no bind pose (e.g. a root bone parented directly to
    the scene root, or to an un-posed `Null` Model) receives
    `bone_to_parent == bone_to_world`. This corresponds to the parent
    world transform being the identity, the natural extension of
    the doc's *"approximated from the parent world transform"*
    statement to the no-parent edge case.
  - Per `docs/3d/fbx/fbx-binary-properties70.md` the bind-pose record,
    `bone_to_parent` is documented as: *"Matrix from node local
    space to parent space. FBX only stores world transformations so
    this is approximated from the parent world transform."* No new
    on-disk reading — the derivation runs
    entirely on the already-decoded bind-pose set and the
    `scene::build_scene` scene-graph parentage.
  - 6 new unit tests in `src/pose.rs::tests`: `mat4_mul` identity /
    translation-composition correctness, root-bone parent-local
    equals world, child-bone parent-local equals inverse-parent ×
    child, child with unposed parent falls back to world, no-pose
    no-op for the parent-local pass. 1 new integration test in
    `tests/synthetic_pose.rs::bind_pose_parent_local_chains_through_scene_graph`
    builds a two-bone chain (parent at world (10, 0, 0), child at
    (10, 5, 0)) with a `Pose: BindPose` posing both bones and the
    `Connections` wiring `301 → 300 → root`; asserts the parent
    bone's parent-local equals its world, and the child's
    parent-local resolves to a translation of (0, 5, 0).
  - Test count: 126 → 132 unit (+6), 25 → 26 integration (+1).
  - References: `docs/3d/fbx/fbx-binary-properties70.md` the bind-pose record
    (the `bone_to_world` + `bone_to_parent` field definitions + the
    *"FBX only stores world transformations so this is approximated
    from the parent world transform"* note).

- Round 219 — **`GlobalSettings` element decode** (advances the
  "Coordinate-system / unit-scale auto-conversion" README "Lacks"
  tail to the *decoded but not auto-converted* state).
  - New `globals` module exposes
    `extract_global_settings(&FbxDocument, &mut Scene3D) -> usize`.
    Walks the top-level `GlobalSettings { Properties70 { P: ... } }`
    block via the existing `crate::properties70::PropertyMap` and
    surfaces every well-known P-record onto `Scene3D::extras` under
    the `"fbx:<snake_case>"` key convention (`fbx:up_axis`,
    `fbx:unit_scale_factor`, `fbx:ambient_color`, `fbx:default_camera`,
    `fbx:time_span_start`, ...). The recognised name list is sourced
    directly from the cubes-ascii-v7500.fbx fixture's GlobalSettings
    block + the box.fbx sample documented in
    `docs/3d/fbx/fbx-binary-properties70.md` §4 (`UpAxis` /
    `UpAxisSign` / `FrontAxis` / `FrontAxisSign` / `CoordAxis` /
    `CoordAxisSign` / `OriginalUpAxis` / `OriginalUpAxisSign` /
    `UnitScaleFactor` / `OriginalUnitScaleFactor` / `AmbientColor` /
    `DefaultCamera` / `TimeMode` / `TimeProtocol` /
    `SnapOnFrameMode` / `TimeSpanStart` / `TimeSpanStop` /
    `CustomFrameRate` / `CurrentTimeMarker`). Unrecognised names
    round-trip through `FbxDocument` but do not surface to extras
    (so a future round can opt in to additional names without an
    extras-key collision).
  - `UnitScaleFactor` is additionally translated to typed
    `Scene3D::unit`: `100.0` → `Unit::Centimetres`, `1.0` →
    `Unit::Metres`. These are the two values explicitly tied to
    `unit_meters` in `docs/3d/fbx/fbx-binary-properties70.md` (*"Most
    unit-aware FBXs are expressed in centimeters
    factor 100) and metres (factor 1) — the relation
    `unit_meters = 1 / UnitScaleFactor` holds for both. Other
    values leave `scene.unit` at the `Scene3D::new` default; the
    raw factor stays available on `extras["fbx:unit_scale_factor"]`
    for callers that need the literal exporter-side value.
  - `KTime` records (`TimeSpanStart` / `TimeSpanStop`) surface as
    i64 ticks to preserve every documented unit of precision (the
    KTime constant is ~`4.6e10` ticks/second and a long
    `TimeSpanStop` is in the `~4e14` range — beyond f64-exact
    integer territory). Downstream consumers can convert to seconds
    with the `animation::KTIME_TICKS_PER_SECOND` constant.
  - **No axis auto-conversion.** The `UpAxis` / `FrontAxis` /
    `CoordAxis` integer enum mapping to `oxideav_mesh3d::Axis`
    (positive/negative X/Y/Z) variants is not in the staged docs
    (the coordinate-axis enum is documented as an
    enum but the *FBX-P-record-int → axis-variant* table itself is
    absent). The raw ints surface on `extras` and
    `Scene3D::up_axis` / `front_axis` stay at the `Scene3D::new`
    defaults. A follow-up docs-staging round can close this loop.
  - **No geometry transformation.** Module only *decodes* the
    settings into `Scene3D` metadata; transforming the geometry
    into a target axis/unit frame (e.g. converting cm → m by
    scaling every position by 0.01) is a separate follow-up — the
    `Scene3D` shape doesn't yet have a non-trivial axis-conversion
    primitive.
  - Called from `scene::build_scene` first (before
    `extract_deformers` / `extract_animations` / etc.) so any
    downstream module that consults `Scene3D::extras` finds them
    populated. The empty-scene fallback at end-of-`build_scene`
    now retains the GlobalSettings-derived `extras` + `unit`
    rather than discarding them.
  - 15 new unit tests in `src/globals.rs::tests` cover the missing
    / empty / unrecognised-name no-op paths, the per-type-bucket
    decode (int / KTime long / double / KString / Vec3), the
    UnitScaleFactor → Unit::{Centimetres, Metres} mapping + the
    "unknown factor leaves unit unchanged" path, the
    snake_case extras-key generator, an epsilon-tolerance check
    around the canonical UnitScaleFactor values, the
    no-clobber-prior-extras invariant, and a "full fixture" set
    that decodes all 19 P-records from the cubes fixture in one
    pass. 1 new integration test in
    `tests/synthetic_global_settings.rs` hand-builds a binary
    v7400 FBX with the full GlobalSettings P-record block and
    asserts the public `FbxDecoder::decode` path lifts every
    documented bucket onto `Scene3D::extras` + maps
    `UnitScaleFactor = 100.0` to `Scene3D::unit = Centimetres`.
    1 new integration test in `tests/ascii_fixture.rs` re-checks
    the ASCII round-trip on the real cubes fixture
    (`UnitScaleFactor=1` → `Unit::Metres`, `DefaultCamera` and
    `TimeMode` reach extras).
  - Test count: 110 → 126 unit (+16), 23 → 25 integration (+2).
  - References: `docs/3d/fbx/fbx-binary-properties70.md` §4
    (Properties70 grammar + the box.fbx GlobalSettings sample
    block); `docs/3d/fbx/fbx-ascii-grammar.md` §7 (top-level
    section list) / §8 (`P:` ASCII form);
    `docs/3d/fbx/fbx-binary-properties70.md` (the cm:0.01 / m:1.0
    `unit_meters` documentation);
    `docs/3d/fbx/fbx-binary-properties70.md` the GlobalSettings section (the
    typed scene-settings struct field list); the
    cubes-ascii-v7500.fbx fixture's GlobalSettings block (full P-
    record set).
- Round 213 — **ASCII FBX writer** (closes the round-200 "ASCII
  writer NYI" tail). New `ascii_writer` module exposes
  `write_ascii_document(&FbxDocument)` and
  `write_ascii_document_with_options(&doc, &AsciiWriterOptions)`.
  Emits the document back as ASCII text per the observer grammar at
  `docs/3d/fbx/fbx-ascii-grammar.md`:
  - §1 / §7a — two-line banner `; FBX <maj>.<min>.<patch> project
    file` + `; ----` (optional via
    `AsciiWriterOptions::emit_banner(false)`; the inner
    `FBXHeaderExtension { FBXVersion }` leaf is the parser's
    canonical version source, banner digits are informational).
  - §3 / §3a / §4 — body-form `Key:  { ... }` (two-space quirk for
    empty value-lists; single-space for non-empty) vs leaf-form
    `Key: <values>`; TAB-per-depth indentation.
  - §5 — scalar lexical forms: integer / full-precision f64 via
    Rust's `{:?}` shortest-round-trip formatter / `"..."` strings
    with backslashes copied through literally (per the §5 path
    string example) / bare `T` / `F` booleans.
  - §6 — typed array shorthand `Key: *N { a: v1,v2,... }` for every
    numeric-array variant (`F32Array`, `F64Array`, `I32Array`,
    `I64Array`, `BoolArray` rendered as `0` / `1`).
  - Round-trip closure `parse(write(parse(src))) == parse(src)`
    holds at the typed-tree level (the writer is canonical at the
    AST level; ASCII permits many lexically-distinct printings of
    the same tree). Validated against the staged
    `docs/3d/fbx/fixtures/cubes-ascii-v7500.fbx` fixture (full §7
    section coverage, both float and int typed arrays, Cyrillic
    identifiers, backslash paths).
  - Edge cases: empty arrays narrow to `I32Array([])` on re-read
    (grammar §6 carries no type evidence in zero-element form);
    binary-only `Raw` blobs surface a clean `Error::invalid`
    (grammar §5 has no `R` form); strings carrying an interior `"`
    or newline are rejected (grammar §5 strings stay on one line
    and use no escape mechanism).
  - 14 new module-level tests covering each grammar rule, an
    end-to-end fixture round-trip, and every error path.
  - New public exports: `ascii_writer::write_ascii_document`,
    `write_ascii_document_with_options`, `AsciiWriterOptions`.

- Round 207 — **Light / Camera `NodeAttribute` surfacing** (the
  long-standing DOCS-GAP "Light / Camera node attributes" bullet on
  the README "Lacks" list).
  - New `lights_cameras` module exposes
    `extract_lights_and_cameras(&FbxDocument, &mut Scene3D,
    &HashMap<i64, NodeId>)`. Walks the top-level
    `Objects { NodeAttribute }` records whose third-property subtype
    string (per `docs/3d/fbx/fbx-binary-properties70.md` §6) is
    `"Light"` or `"Camera"`, decodes the inner `Properties70` block
    via the existing `crate::properties70::PropertyMap`, and binds
    the result onto the owning `Model`'s scene-graph
    `Node::light` / `Node::camera` via the `NodeAttribute -> Model`
    `OO` connection.
  - **Light decode** — `LightType` (the FBX light-type enum:
    0=Point, 1=Directional, 2=Spot, 3=Area, 4=Volume) picks the
    `oxideav_mesh3d::Light` variant. `Color` × `Intensity` populate
    the variant's color + intensity, with the documented
    `intensity × 0.01` scale applied per
    `docs/3d/fbx/fbx-binary-properties70.md` the DCC-percentage 0.01x scale.
    `DecayType != 0` promotes `DecayStart` to the light's `range`;
    `Spot` reads `InnerAngle` / `OuterAngle` (full-cone degrees) and
    converts to mesh3d's half-cone radians convention. `CastShadows`
    + the raw `DecayType` int are stashed on the owning
    `Node::extras` (`fbx:cast_shadows` / `fbx:decay_type`). Area
    (3) and Volume (4) lights fall back to `Light::Point` and tag
    `Node::extras["fbx:light_type"]` so the lossy mapping is
    recoverable.
  - **Camera decode** — `CameraProjectionType` picks `Perspective`
    (0) / `Orthographic` (1). `FieldOfViewY` maps directly to
    mesh3d's `yfov` (degrees → radians); `FieldOfView` /
    `FieldOfViewX` (horizontal) is converted via the aspect ratio
    via the FBX horizontal-aperture convention as
    `yfov = 2 * atan(tan(xfov/2) / aspect)`. `NearPlane` / `FarPlane`
    populate `znear` / `zfar`; `AspectWidth` / `AspectHeight` collapse
    to the `aspect_ratio` field, and the absolute pair round-trips
    through `Node::extras["fbx:camera_resolution"]` (per
    the fixed-resolution aspect mode, where the same fields can
    carry pixel resolution). Orthographic cameras read `OrthoZoom`
    as the vertical half-extent and derive `xmag` via the aspect
    ratio.
  - All P-record property names are taken verbatim from
    `docs/3d/fbx/fbx-binary-properties70.md` §4 + §6 (the FBX-SDK Light / Camera attribute `P`-records); the §6
    NodeAttribute discriminator and §4 P-record grammar live in
    `docs/3d/fbx/fbx-binary-properties70.md`. No FBX-implementation
    source consulted (not the Autodesk FBX SDK, assimp's FBX
    importer, Blender `io_scene_fbx`, nor `ufbx`'s C source).
  - 9 new unit tests in `src/lights_cameras.rs` cover each light
    variant (Point + Directional + Spot cone math + Area→Point
    kind-tag fallback), each camera projection (FoVY-priority
    Perspective + horizontal-FoV-derives-yfov + Orthographic), and
    both negative paths (missing owning Model → silent ignore;
    non-Light/non-Camera subtype → skipped). 1 new integration test
    in `tests/synthetic_light_camera.rs` assembles a binary v7400
    FBX with one Light + one Camera `NodeAttribute`, runs it
    through the public `FbxDecoder::decode` path, and asserts the
    bound `Scene3D::lights` / `.cameras` arenas + the owning node's
    `Node::light` / `.camera` / `.extras` payload.
  - Test count: 87 → 96 unit (+9), 13 → 14 integration (+1).
- Round 200 — **ASCII FBX reader** (the headline `oxideav-fbx` "lacks"
  bullet for ~15 rounds).
  - New `ascii` module exposes `is_ascii_fbx(&[u8]) -> bool` (banner
    sniff) and `parse(&[u8]) -> Result<FbxDocument>` (full grammar).
    Produces the **same** typed `FbxDocument` / `FbxNode` /
    `FbxProperty` tree the `binary` reader produces, so every
    downstream consumer (`scene::build_scene` / geometry /
    material / animation / deformer / pose / properties70) handles
    ASCII inputs without further work.
  - `FbxDecoder::decode` now dispatches to either `binary::parse` or
    `ascii::parse` based on the leading bytes (binary `Kaydara FBX
    Binary  \0` magic vs. `; FBX <ver>` banner comment, optionally
    after a UTF-8 BOM). Bytes matching neither return a single
    sniff-failure error rather than the prior wholesale ASCII
    rejection. Grammar source is the observer trace in
    `docs/3d/fbx/fbx-ascii-grammar.md` (#5; observer-derived from
    the staged `docs/3d/fbx/fixtures/cubes-ascii-v7500.fbx`
    fixture; no FBX-implementation source consulted).
  - Coverage:
    - Comments (`;` to end-of-line, full-line + trailing forms).
    - Node-with-body (`Key: <value-list>? { ... }`) and leaf-node
      (`Key: <value-list>`) forms per §3.
    - Object opening lines `UID, "ClassTag::Name", "SubType"` per
      §7c, surfaced as 3-property `[I64, String, String]` — the
      exact shape `crate::scene` reads from the binary side.
    - Typed-array shorthand `Key: *N { a: v1,v2,... }` per §6.
      Element typing: float-shaped tokens (`.` / `e` / `E`)
      promote the whole array to `F64Array`; otherwise the array
      narrows to `I32Array` when every element fits in `i32`
      (matches the binary `i` variant the geometry puller of
      `PolygonVertexIndex` / `UVIndex` / `Materials` requires
      verbatim), or falls back to `I64Array` when any element
      overflows (matches the binary `l` variant the animation
      module's `KeyTime` puller accepts).
    - Scalar value lexing per §5: signed integers, decimal /
      exponent floats, double-quoted strings (backslashes
      preserved literally per §5), bare-letter `T` / `F`
      booleans. `T` / `F` are bare booleans **only** when the
      next byte is not an identifier-continuation character (the
      `TimeMode`-keyword regression is guarded).
    - UTF-8 strings preserved byte-for-byte (the fixture's
      Cyrillic `Model::Куб1` survives the round-trip).
    - `FBXVersion: 7500` inside `FBXHeaderExtension` surfaces as
      `FbxDocument::version`; defaults to `7400` if absent. UTF-8
      BOM at file start is stripped.
  - 15 new unit tests in `src/ascii.rs` cover the grammar's
    minimal shell, object opening lines, typed arrays (floats +
    ints + i32→i64 fall-back + trailing-brace-space + count
    mismatch), bare-boolean disambiguation, `P:`-record decoding
    with `Compound` / scalar / vec3 / backslash-path payloads,
    comment placement, value-then-body node form, and a full
    end-to-end decode of the staged
    `docs/3d/fbx/fixtures/cubes-ascii-v7500.fbx` fixture through
    both the document walker AND `scene::build_scene`. 2 new
    `decoder::tests` add the ASCII-dispatch path + the
    neither-binary-nor-ASCII sniff failure.
  - 3 new integration tests in `tests/ascii_fixture.rs` re-exercise
    the public sniff / decode entry points on the same fixture;
    the legacy `synthetic_quad::ascii_input_returns_unsupported`
    is updated to reflect the new accept-then-validate path.
  - Test count: 71 → 87 unit (+16), 90 → 93 integration (+3).
- Round 194 — multi-UV-set surfacing on `Primitive::uvs`.
  - Every `LayerElementUV` record on a `Geometry` element is now
    surfaced as a separate per-corner `[f32; 2]` buffer on
    `Primitive::uvs` (one entry per FBX UV channel, in document
    order). Mirrors the round-184 multi-channel pattern landed for
    `LayerElementColor` / `Primitive::colors`. Per
    `docs/3d/fbx/fbx-binary-properties70.md` §6.4, an FBX mesh may carry several UV layers
    (diffuse + lightmap is the canonical pair) and the first set is
    the primary UV channel; we surface every
    set without aliasing — `prim.uvs[0]` is the `vertex_uv`-equivalent
    first set and `prim.uvs[1..]` are the additional channels.
  - Decode shape is unchanged from round 1: the existing 2-component
    `pull_layer_vec2` puller honours
    `MappingInformationType ∈ {ByPolygonVertex, ByVertex}` and
    `ReferenceInformationType ∈ {Direct, IndexToDirect}` per
    `docs/3d/fbx/fbx-binary-properties70.md` §"Attributes" and the
    `LayerElement*` sub-discriminator rules in
    `docs/3d/fbx/fbx-binary-properties70.md` §6. The only delta is
    swapping `.children_named("LayerElementUV").next()` for the
    full iterator.
  - New `tests/synthetic_uv.rs` carries two integration tests:
    1. `single_uv_set_matches_cubes_ascii_fixture` constructs a
       synthetic binary FBX whose `Vertices` / `PolygonVertexIndex`
       / `LayerElementUV` arrays are the same byte-values as the
       first mesh in the staged
       `docs/3d/fbx/fixtures/cubes-ascii-v7500.fbx` ASCII fixture
       (8 unique positions, 24 PVI with bitwise-NOT quad-end
       markers, 14 unique UV pairs, 24 UVIndex slots,
       `ByPolygonVertex` / `IndexToDirect`), decodes it through
       `FbxDecoder`, and asserts the reconstructed UV array has
       the expected 36-corner length (6 quads × 2 triangles × 3),
       that hand-checked spot-values match (corners 0–5 + last)
       and that every emitted UV pair is one of the 14 ground-truth
       values from the fixture.
    2. `two_uv_sets_surface_in_document_order` adds a second
       `LayerElementUV` (layer index 1, all-zero U, arithmetic
       V-ramp, reversed UVIndex) to the same cube and asserts both
       channels populate `prim.uvs[0]` and `prim.uvs[1]` correctly.
  - Test count: 88 → 90 integration (+2); unit unchanged at 71.

## [0.0.2](https://github.com/OxideAV/oxideav-fbx/compare/v0.0.1...v0.0.2) - 2026-05-30

### Other

- Round 191: Properties70 P-record decoder + Material PBR factor decode
- Round 184: vertex colours (LayerElementColor) on Primitive::colors
- Round 178: multi-material slot table via LayerElementMaterial
- drop Scene3D::validate() from pose test (published mesh3d lacks it)
- Round 97: bind-pose (Pose / "BindPose") surfacing on Scene3D
- Round 5: Material / Texture / Video surfacing on Scene3D
- Round 4: opt-in zlib deflate (Encoding == 1) for writer arrays
- Round 3: binary writer (decoder round-trip closure)
- Round 2: animation + deformer surfacing
- release v0.0.1 ([#1](https://github.com/OxideAV/oxideav-fbx/pull/1))

### Added

- Round 191 — `Properties70` `P`-record decoder + Material PBR
  factor decode.
  - New `properties70` module exposes a typed `PropertyMap` decoded
    from the five-field `P`-record grammar staged in
    `docs/3d/fbx/fbx-binary-properties70.md` §4
    (`name`, `typeName`, `label`, `flags`, `value...`). Supports
    `Compound` / scalar (`int` / `enum` / `double` / `Number` /
    `KTime` / `ULongLong` / `KString` / `bool`) / vec3
    (`ColorRGB` / `Color` / `Vector3D` / `Vector` /
    `Lcl Translation` / `Lcl Scaling`) value shapes per the
    `(NumProperties − 4)`-count branch rules in the docs §4 sample.
    Mixed `bool`-typed payloads with `I` / `L` wire codes (older
    FBX-2014 exporters) honour the `typeName` for unambiguous decode.
  - `material::apply_properties70` populates the matching channels on
    each FBX `Material` element's typed `oxideav_mesh3d::Material`:
    `DiffuseColor` × `DiffuseFactor` → `base_color` rgb;
    `Opacity` → `base_color[3]` + `AlphaMode::Blend` when < 1;
    `EmissiveColor` × `EmissiveFactor` → `emissive_factor`;
    `Shininess` / `ShininessExponent` (Blinn-Phong specular exponent)
    → `roughness` via `sqrt(2 / (n + 2))`; `ReflectionFactor` →
    `metallic`; `ShadingModel` (top-level leaf or Properties70
    P-record — docs §6 documents both placements) →
    `Material::extras["fbx:shading_model"]`.
  - 10 new unit tests across `src/properties70.rs` (`decode_scalar_*`,
    `decode_vec3_color`, `decode_kstring`, `decode_ktime_long`,
    `decode_compound_no_value`, `from_element_finds_properties70_child`,
    `missing_properties70_returns_empty_map`,
    `bool_typed_payload_with_int_wire`, `lcl_translation_triple`)
    and `src/material.rs::tests` (`properties70_diffuse_color_factor_applied_to_base_color`,
    `properties70_opacity_sets_alpha_and_blend_mode`,
    `properties70_emissive_color_factor_applied`,
    `properties70_shininess_converts_to_roughness`,
    `properties70_reflection_factor_sets_metallic`,
    `shading_model_top_level_leaf_captured_in_extras`).
    `cargo test -p oxideav-fbx` 71 unit tests + 17 integration tests
    pass.
  - Unblocks the "Material PBR-factor / colour decode" gap that was
    `Lacks`-tailed since round 5. The `Light` / `Camera` NodeAttribute
    gap that depended on the same `Properties70` grammar is now
    decodable but kept for a follow-up round (needs separate
    NodeAttribute element-graph plumbing).

- Round 184 — vertex-colour (`LayerElementColor`) surfacing on
  `Primitive::colors`.
  - New `pull_layer_vec4` puller in `geometry.rs` — the 4-component
    sibling of `pull_layer_vec3` (Normals / Tangents). Reads the
    `Colors` (`d`-array of RGBA quadruples) sub-record + optional
    `ColorIndex` (`i`-array) indirection per
    `docs/3d/fbx/fbx-binary-properties70.md` §"Attributes". Mapping mode
    `ByPolygonVertex` and `ByVertex` flatten to one `[f32; 4]` per
    triangle corner via the same `Triangulation::corner_pvi_index` /
    `corner_indices` lookup `pull_layer_vec3` uses; reference modes
    `Direct` and `IndexToDirect` are both supported. The on-disk
    record name follows the FBX-7.x LayerElement
    derivation rounds 1–5 used (`vertex_uv` → `LayerElementUV`,
    `vertex_normal` → `LayerElementNormal`, so `vertex_color` →
    `LayerElementColor`).
  - `extract_geometry_mesh_with_corners` walks every
    `LayerElementColor` sub-record in document order and pushes one
    per-corner buffer per layer onto `Primitive::colors`, mirroring
    the primary colour set + the additional colour sets
    exposure pattern. Layers whose mapping mode the puller doesn't
    recognise (`AllSame`, `ByPolygon`, `NoMappingInformation`) skip
    rather than fabricate a misattributed per-corner buffer.
  - Five new unit tests in `src/geometry.rs::tests`:
    `layer_color_by_polygon_vertex_direct_flattens_per_corner`,
    `layer_color_by_vertex_index_to_direct_indirects_through_color_index`,
    `layer_color_rejects_non_multiple_of_four`,
    `layer_color_unknown_mapping_returns_none`,
    `extract_geometry_mesh_surfaces_two_color_sets_in_document_order`.
    One new integration test in
    `tests/synthetic_vertex_color.rs` builds a 2-triangle quad with
    a single `LayerElementColor` sub-record + four RGBA quadruples
    and asserts the per-corner colour buffer reaches
    `Primitive::colors[0]` via `FbxDecoder::decode`, with the
    correct fan-triangulated colour-at-corner assignment.
- Round 178 — multi-material slot table via `LayerElementMaterial`
  surfacing.
  - `geometry.rs` extends `Triangulation` with
    `tri_polygon_index: Vec<u32>` (per-triangle index into the source
    polygon array) and `polygon_count: u32` (negative-end-marker count
    in `PolygonVertexIndex`). Fan triangulation now records which
    source polygon each emitted triangle came from, so per-polygon
    layer payloads can be expanded to per-corner buffers without a
    second pass over the geometry.
  - New `pull_layer_material_slots(layer, &triangles)`: reads the FBX
    `LayerElementMaterial` sub-record per
    `docs/3d/fbx/fbx-binary-properties70.md` §6.4 (LayerElementMaterial). Supports both
    `MappingInformationType=AllSame` (single broadcast slot — the FBX
    default, also the exporter shorthand of a one-entry `Materials`
    array with no mapping mode header) and
    `MappingInformationType=ByPolygon` (one slot per source polygon,
    expanded to one slot per triangle corner via
    `Triangulation::tri_polygon_index`). Unknown mapping modes
    (`ByVertex` on materials etc.) return `None`, falling through to
    the legacy single-binding wiring via the "fall back to all-same"
    tolerance.
  - The per-corner slot index buffer lands on
    `Primitive::extras["fbx:face_material_slots"]` as a JSON array of
    `u32`s (length == `corner_indices.len()`); the original mapping
    mode lands on `Primitive::extras["fbx:material_mapping"]` for
    diagnostics.
  - `material.rs` widens the per-Model material wiring to record every
    `Material -> Model` OO connection in slot order: the resulting
    slot table lands on `Primitive::extras["fbx:material_slots"]` as a
    JSON array of `MaterialId.0`s (a key that indexes the same slot
    space as `fbx:face_material_slots`). Single-binding renderers see
    no change — `Primitive::material` still defaults to slot 0, and
    the table is only written when the model carries more than one
    connected material.
  - Six new unit tests in `src/geometry.rs::tests`:
    `triangulation_tracks_polygon_index`,
    `layer_material_all_same_broadcasts_single_slot`,
    `layer_material_by_polygon_per_polygon_payload`,
    `layer_material_by_polygon_length_mismatch_errors`,
    `layer_material_single_entry_treated_as_all_same`,
    `layer_material_unknown_mapping_returns_none`. One new integration
    test `tests/synthetic_multi_material.rs::multi_material_by_polygon_surfaces_slot_table_and_per_face_indices`
    exercises a 2-triangle / 2-material synthetic binary FBX through
    `FbxDecoder::decode`, asserting the slot table, the per-corner
    index buffer, the mapping-mode crumb, and the single-binding
    fallback are all present on the decoded `Primitive`.
- Round 97 — bind-pose (`Pose` element, subtype `"BindPose"`) surfacing
  on `Scene3D`.
  - New `pose` module: `extract_poses(&doc, &mut scene, &model_nodes)`
    walks the top-level `Objects` records for `Pose` elements whose
    subtype (property[2]) is `"BindPose"` and reads each
    `PoseNode { Node : i64 <bone Model id>, Matrix : d[16] }`
    sub-record. `Matrix` is a direct `d`-array (16 doubles, row-major),
    read with the same shape as the deformer module's `Transform` /
    `TransformLink` 4x4 reads — it does **not** live inside a
    `Properties70` `P`-record, so this round stays clear of the
    still-unstaged FBX `P`-record grammar that gates the `material`
    colour-factor decode.
  - Per `docs/3d/fbx/fbx-binary-properties70.md` §5–§7: a bind pose records each bone's world transform
    (`bone_to_world`, *"FBX only stores world transformations"*) and
    sets `is_bind_pose`. The on-disk record name follows the same
    FBX-7.x record shape rounds 1–4 used for
    `Transform` / `TransformLink` / `Indexes` / `Weights`.
  - Two effects on the decoded `Scene3D`:
    - Each posed bone's world matrix is stashed into the bone
      `Node`'s `extras["fbx:bind_pose"]` (16-element `f64` JSON array,
      row-major), round-tripping the bind pose even for bones that are
      not part of any `Skeleton` (a `Pose` exported without a skin
      deformer).
    - Inverse-bind refinement: a `Skeleton` joint whose cluster did
      **not** carry an explicit `TransformLink` sub-record (the
      deformer module defaults that slot to identity, yielding an
      identity inverse-bind) is back-filled from the bind pose as
      `inverse(bone_to_world)` — the doc's documented *"approximated
      from the parent world transform"* case. Joints that already have
      a real inverse-bind (cluster carried a link matrix) are left
      untouched.
  - Called from `scene::build_scene` after `extract_deformers` so the
    refinement can see the skeletons the deformer module produced.
  - Six new unit tests in `src/pose.rs::tests`: `Matrix` row-major
    read, bind-pose-into-node-extras, non-`"BindPose"` subtype ignored,
    identity-inverse-bind refinement, real-inverse-bind not overwritten,
    no-`Pose`-element no-op. One new integration test in
    `tests/synthetic_pose.rs` exercises the full `FbxDecoder` pipeline
    through a hand-built binary fixture (Geometry + Model + LimbNode +
    Skin + link-less Cluster + `Pose`/`BindPose` + 6 connections),
    verifying the refined inverse-bind, the node-extras stash, and a
    clean `Scene3D::validate()`.
  - **Not surfaced (DOCS-GAP):** Light / Camera `NodeAttribute`
    decode. The on-disk `NodeAttribute` record name, the `"Light"` /
    `"Camera"` subtype discriminators, and every attribute *value*
    (`Color` / `Intensity` / `LightType` for lights; `FieldOfView` /
    `AspectWidth` / `NearPlane` for cameras) live inside
    `Properties70 { P: ... }` records whose grammar is absent from the
    staged `docs/3d/fbx/` corpus (verified: no `NodeAttribute`,
    `Properties70`, `"Light"` / `"Camera"` subtype literal appears in
    any staged doc). `oxideav_mesh3d::Camera` / `Light` + the
    `Node::camera` / `Node::light` slots are ready; blocked pending a
    staged FBX `Properties70` `P`-record grammar.

- Round 5 — Material / Texture / Video surfacing on `Scene3D`.
  - New `material` module: `extract_materials(&doc, &mut scene,
    &model_to_mesh, &model_nodes)` walks the top-level `Objects` records
    for `Material`, `Texture`, and `Video` element types, then walks
    `Connections` for the three documented wiring shapes:
    - `Material -> Model` OO connections assign a surface to a model.
    - `Texture -> Material` OP connections carry the channel name in
      `properties[3]` (`"DiffuseColor"`, `"NormalMap"`, `"EmissiveColor"`,
      plus the Maya/3ds-Max exporter aliases — see
      `docs/3d/fbx/fbx-binary-properties70.md` the FBX classic-material map names).
    - `Video -> Texture` OO connections wire embedded media into the
      texture record.
  - One `oxideav_mesh3d::Material` per FBX `Material` element, with its
    `name` field populated. PBR factors (`base_color`, `metallic`,
    `roughness`, `emissive_factor`) stay at the `Material::new()`
    glTF defaults pending a staged FBX `P`-record (Properties70)
    grammar in `docs/3d/fbx/` (deferred — the spec is mentioned but
    not transcribed in the currently-staged Blender binary doc + clean-room
    site docs).
  - One `oxideav_mesh3d::Texture` per FBX `Texture` element. The
    decoder prefers the embedded `Video.Content` `R`-blob (built via
    `Texture::from_encoded(mime, bytes)` with the MIME inferred from
    `Video.Filename` / `Video.RelativeFilename`), falling back to
    `RelativeFilename` / `FileName` via `Texture::from_uri(uri)` for
    files that reference external assets.
  - `Connections OP Texture -> Material(prop_name)` wires the typed
    `Material::base_color_texture` / `normal_texture` /
    `emissive_texture` / `metallic_roughness_texture` /
    `occlusion_texture` slots when `prop_name` matches one of the
    recognised aliases. Unrecognised channels round-trip via the
    underlying `FbxDocument` but don't surface a typed binding.
  - `Connections OO Material -> Model` sets the first connected
    material on every `Primitive` of the model's mesh
    (`Primitive::material`). Multi-material meshes via
    `LayerElementMaterial` per-face indices are NYI — round 5 ships
    one material per mesh (`face_material` simplification).
  - Six new unit tests in `src/material.rs::tests`: material name +
    primitive binding, external-URI texture decode, DiffuseColor OP
    binding to `base_color_texture`, embedded Video.Content binding
    via `Texture::from_encoded`, unrecognised-OP-name no-op, and
    orphan-material (no Model OO) still surfaces in the materials
    arena. One new integration test in
    `tests/synthetic_material.rs` exercises the full `FbxDecoder`
    pipeline end-to-end through a hand-built binary fixture
    (Geometry + Model + Material + Texture + Video + 5 connection
    records).

- Round 4 — opt-in deflate (`Encoding == 1`) for writer array properties.
  - New `WriterOptions` struct + `write_document_with_options(&doc, &opts)`
    entry point. `WriterOptions::compress_arrays_at(threshold)` switches
    array properties whose raw payload (`ArrayLength * elemSize`) is at
    least `threshold` bytes from the round-3 `Encoding == 0` (raw) form
    to `Encoding == 1` (zlib deflate) per Alexander Gessler / Blender
    Foundation, *FBX Binary File Format Specification* §"Array types"
    (the only two `Encoding` values the doc enumerates).
  - `WriterOptions::compression_level(level)` forwards to
    `miniz_oxide::deflate::compress_to_vec_zlib`'s level argument
    (`0..=10`, default `6` to match zlib's `Z_DEFAULT_COMPRESSION`).
    The encoder writes the post-deflate buffer length into the
    `CompressedLength` field; `ArrayLength` remains the element count
    so the existing parser's "inflated array length mismatch" guard
    still applies.
  - **Never inflates on purpose**: when deflate would produce a buffer
    larger than the raw payload, the writer falls back to
    `Encoding == 0` so the on-disk size cannot regress versus the
    legacy `write_document` path.
  - Default `WriterOptions::default()` keeps `compress_arrays = None`,
    so the existing `write_document` (now a thin
    `write_document_with_options(doc, &WriterOptions::default())`
    wrapper) produces byte-identical output to round 3. The
    `parser_output_writes_back_unchanged` regression test still passes
    bit-for-bit.
  - Measured delta on a 32×32 quad-grid fixture (3 072-double
    `Vertices` array + 3 844-int `PolygonVertexIndex` array):
    raw 40 346 bytes → compressed 8 326 bytes (≈ 20.6 % of the raw
    size; `tests/writer_roundtrip.rs::deflate_compressed_grid_round_trips_through_full_decoder`).
    The compressed output is re-decoded through the full `FbxDecoder`
    pipeline and verified to round-trip the document tree + the
    geometric `Scene3D` (mesh count, primitive topology, per-corner
    position count).
  - Six new tests in `src/writer.rs::tests`: opt-in shrink behaviour,
    below-threshold skip, inflate-fallback guard, 64-bit layout under
    compression, and a default-options byte-for-byte regression
    against round 3.

- Round 3 — binary writer (decoder/parser round-trip closure).
  - New `writer` module: `write_document(&FbxDocument) -> Result<Vec<u8>>`
    emits the 27-byte header + recursive Node Records + final
    NULL-record sentinel per Alexander Gessler / Blender Foundation,
    *FBX Binary File Format Specification* (`docs/3d/fbx/blender-fbx-binary-format.html`).
    All property type codes — scalars `Y C I F D L`, arrays
    `f d l i b`, specials `S R` — are written; the 32-bit (pre-7500)
    vs 64-bit (≥ 7500) Node Record layout is auto-selected from
    `FbxDocument::version`. Arrays use `Encoding == 0` (raw) for
    byte-determinism (the Gessler doc allows both forms; readers
    accept either).
  - Round-trip closure: `binary::parse` + `writer::write_document` is
    deterministic and self-inverse on every `FbxDocument` the parser
    produces. Verified by `tests/writer_roundtrip.rs`: a hand-built
    `FbxDocument` mirroring the synthetic-quad fixture serialises +
    re-decodes to an equal scene at both layout widths, and a
    parser-output → writer → parser → writer chain yields the
    identical byte buffer twice.
  - **No Autodesk footer is emitted.** The Gessler doc records the
    bytes after the top-level NULL-record as *"a footer with unknown
    contents"*; our parser already tolerates files that end at EOF,
    so files this writer produces round-trip through our own pipeline
    but may be flagged by SDKs that validate the trailer signature.
  - Scene3D-level `Mesh3DEncoder` impl (the inverse of
    `scene::build_scene`) remains NYI; this round only ships the
    lower-level `FbxDocument` → bytes serialiser.
  - **ASCII FBX remains NYI** — and unblockable on the current docs
    corpus. The staged `docs/3d/fbx/README.md` §"What's covered (and
    what isn't)" explicitly records that no ASCII grammar reference
    is mirrored (Blender's writeup is binary-only; Kaydara's
    original FBX 6.x ASCII documentation is no longer on the public
    web). Implementing ASCII FBX without re-deriving the grammar
    from ufbx C source / Blender's GPL `io_scene_fbx` add-on would
    violate the project's clean-room policy.

- Round 2 — animation + deformer surfacing.
  - `AnimationStack` / `AnimationLayer` / `AnimationCurveNode` /
    `AnimationCurve` walk in the new `animation` module produces one
    `oxideav_mesh3d::Animation` per stack. Curves on `Lcl Translation`,
    `Lcl Rotation`, `Lcl Scaling` (default XYZ Euler order, degrees,
    Hamilton-product Euler→quaternion conversion) and morph
    `DeformPercent` are surfaced as typed `AnimationChannel`s. Per-axis
    component curves (`d|X` / `d|Y` / `d|Z`) are merged onto a unified
    keyframe grid with linear interpolation; `KeyTime` is converted
    from FBX KTime ticks (`46_186_158_000` ticks/second) to seconds.
    Per-layer compositing weights, `KeyAttrFlags` interpolation flags,
    and pivot/PreRotation/PostRotation chains stay NYI per the doc's
    per-layer scene-evaluation notes.
  - `Deformer` walk in the new `deformer` module:
    - `Deformer{Skin}` + `Deformer{Cluster}` produce one
      `oxideav_mesh3d::Skeleton` + `oxideav_mesh3d::Skin` per skin
      deformer; per-cluster `TransformLink` / `Transform` matrices are
      composed (`inverse(TransformLink) * Transform`) into the
      skeleton's per-joint inverse-bind matrix; `Indexes` / `Weights`
      are expanded onto the per-corner `Primitive::joints` /
      `Primitive::weights` buffers (top-4 weights per corner, sum-1
      normalised). Skinning method (`SKINNING_METHOD_*`) not surfaced
      — every skin produces LBS-compatible buffers.
    - `Deformer{BlendShape}` + `Deformer{BlendShapeChannel}` +
      `Geometry{Shape}` produce one `oxideav_mesh3d::MorphTarget` per
      channel (taking the most-recent `Shape` per the doc's
      `target_shape` simplification — in-between keyframes ignored).
      Sparse `Indexes` / `Vertices` / `Normals` deltas expand to
      per-corner `MorphTarget::position` / `MorphTarget::normal`.
      `Mesh::weights` is grown one slot per channel, default `0.0`.
  - `geometry::extract_geometry_mesh_with_corners` returns the
    per-corner shared-vertex index buffer alongside the `Mesh` so the
    deformer module can map per-shared-vertex skin / morph payloads
    onto the per-corner `Primitive` layout. Original
    `extract_geometry_mesh` retained as a thin wrapper.

## [0.0.1](https://github.com/OxideAV/oxideav-fbx/releases/tag/v0.0.1) - 2026-05-11

### Other

- Initial commit: oxideav-fbx round 1 (binary container reader + decoder)

### Round 1 details

- Round 1 — initial bootstrap.
  - Binary FBX container reader: 27-byte header parse (Kaydara magic +
    `0x1A 0x00` + version `u32`), recursive Node Record walker with
    pre-7500 (32-bit `EndOffset` / `NumProperties` / `PropertyListLen`)
    and post-7500 (64-bit) layouts auto-selected by the version byte,
    full property type-code dispatcher for primitives (`Y` `C` `I` `F`
    `D` `L`), arrays (`f` `d` `l` `i` `b`) including the
    `ArrayLength` / `Encoding` / `CompressedLength` shape with zlib
    (deflate) decompression of `Encoding == 1`, and special
    string/binary types (`S` `R`).
  - `Mesh3DDecoder` trait impl that walks `Objects { Geometry … }` +
    `Connections { C: "OO", child, parent … }` to produce a `Scene3D`:
    one `Mesh` per `Geometry` element, root-level `Node` per `Model` of
    subtype `Mesh` connected to the geometry, with the polygon-vertex
    array re-indexed into per-vertex glTF-style positions. Negative
    "polygon end marker" indices in `PolygonVertexIndex` are decoded
    per the binary format's two's-complement-bitwise-NOT convention.
  - Per-vertex normals lifted from the first `LayerElementNormal`
    sub-record when its `MappingInformationType` is one of
    `ByPolygonVertex` / `ByVertex` (with optional `IndexToDirect`
    indirection); other mapping modes pass through unmodified for now.
  - ASCII FBX is **explicitly NYI** — input that does not start with
    the binary magic returns `Error::Unsupported("ASCII FBX is not yet
    supported")`. ASCII grammar is documented in the staged
    `docs/3d/fbx/blender-fbx-binary-format.html` text-based-format
    section but not implemented in r1.
  - Encoder is **explicitly NYI** — followup round.
  - Skin / Cluster (deformer) wiring, AnimationStack / Layer / Curve,
    and BlendShape / BlendShapeChannel are all NYI in r1.
  - `register(&mut Mesh3DRegistry)` entry point under the default
    `registry` feature wires the decoder into the framework registry
    under format id `"fbx"` with extension `"fbx"`.
  - Standalone build path (`--no-default-features`) drops the
    `oxideav-core` dependency entirely; the decoder API + trait impl
    stay available through `oxideav-mesh3d`'s own standalone feature
    set.
