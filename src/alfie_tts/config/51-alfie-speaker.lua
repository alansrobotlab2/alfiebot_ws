-- The Jieli USB speaker offers a hardware volume control but ignores it, so
-- PipeWire's volume did nothing and it always played at full level. Scale the
-- audio in software instead. Install: alfie_tts README, "Output device".
table.insert(alsa_monitor.rules, {
  matches = {
    { { "device.name", "matches", "alsa_card.usb-Jieli_Technology*" } },
  },
  apply_properties = {
    ["api.alsa.soft-mixer"] = true,
  },
})
