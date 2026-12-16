// P2-99e-b: OAK-D-Lite FF envelope, mounting interface and installed pose.
// Shared by the arch bracket (p299e-oak-bracket.scad) and the body-F camera
// eye (body-panels-f.scad) so the two can never drift apart. Use with
// `include`; no top-level geometry.
//
// Official Luxonis sources only:
//   https://github.com/luxonis/oak-hardware/tree/master/
//     DM9095_OAK-D-LITE_DepthAI_USB3C/Mechanical
//   https://oak-files.fra1.cdn.digitaloceanspaces.com/
//     OAK-D-Lite/DM9095_enclosure.stp
// STEP FILE_NAME 010-00006_ASM, 2022-01-15, sha256 26a56d59...29461a.
// Official datasheet mechanical drawing: 91 x 28 x 17.5 mm nominal; lenses
// 19 mm above the bottom; back VESA holes 75 mm apart, 18.5 mm above the
// bottom, M4 thread depth 6.5 mm. Direct STEP bounds are 91.105 x 28.180 x
// 17.933 mm and confirm the 75 mm pitch. User mass: 62 g.
//
// Camera-local frame: origin = RGB lens centre on the front face,
// +X = optical axis, +Y = left, +Z = up (enclosure top).

oak_lens = [508, 0, 300];         // RGB optical centre; unchanged P2-99e datum
oak_pitch_deg = 25;               // downward; unchanged
oak_size = [17.933, 91.105, 28.180]; // depth (X), width (Y), height (Z), STEP
oak_lens_above_bottom = 19.17;    // STEP 19.167; drawing nominal 19
oak_m4_y = 37.5;
oak_m4_below_axis = 0.5;          // drawing: 18.5 hole vs 19.0 RGB axis
oak_m4_slot_adjust = 2.5;         // requested longitudinal adjustment, each way
oak_usb_y = 11.1;                 // STEP connector centre, near long-side middle
oak_usb_clear_w = 22;
oak_usb_clear_down = 35;          // plug plus conservative cable-bend corridor

module oak_frame(pitch=oak_pitch_deg) {
  translate(oak_lens) rotate([0, pitch, 0]) children();
}

// Enclosure envelope, optionally grown by `pad` on every side.
module oak_lite_envelope(pad=0, pitch=oak_pitch_deg) {
  oak_frame(pitch)
    translate([-oak_size[0] - pad, -oak_size[1] / 2 - pad, -oak_lens_above_bottom - pad])
      cube([oak_size[0] + 2 * pad, oak_size[1] + 2 * pad, oak_size[2] + 2 * pad]);
}

// USB-C is on the lower long side. This keep-out starts at the enclosure
// bottom and continues down far enough for the plug and the first cable bend.
module oak_usb_c_keepout(pad=0, pitch=oak_pitch_deg) {
  oak_frame(pitch)
    translate([-oak_size[0] - 12 - pad,
               oak_usb_y - oak_usb_clear_w / 2 - pad,
               -oak_lens_above_bottom - oak_usb_clear_down - pad])
      cube([oak_size[0] + 24 + 2 * pad,
            oak_usb_clear_w + 2 * pad,
            oak_usb_clear_down + 2 * pad]);
}

// Union of the RGB FF (69 x 54 deg) and stereo (73 x 58 deg) fields of view as a
// pyramid from the lens, `len` mm long (camera eye / keep-out use).
module oak_fov(len=80, pitch=oak_pitch_deg) {
  oak_frame(pitch) hull() {
    translate([0.5, 0, 0]) cube([1, 2 * oak_m4_y + 10, 10], center=true);
    for (sy = [-1, 1], sz = [-1, 1])
      translate([len, sy * len * tan(36.5), sz * len * tan(29)]) cube(1, center=true);
  }
}
