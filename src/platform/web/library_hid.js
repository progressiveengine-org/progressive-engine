// SPDX-License-Identifier: AGPL-3.0-only
/**
 * WebHID (issue #4 item 1): joysticks and other HID devices the Gamepad API maps
 * badly – a raw input channel beside navigator.getGamepads().
 *
 * The browser offers `navigator.hid` (Chrome/Edge; not Firefox/Safari yet): a device
 * is chosen by the player from a list, then its reports arrive as bytes.  Every HID
 * device carries a report descriptor that says which bit of a report is which axis
 * and button; here the raw bytes are handed to the C++ (platform/web/hid_web.cpp),
 * which parses them (hidreport.cpp) – the descriptor decides, and one device's
 * descriptor is not another's.
 *
 * Answers come back through _fsx_hid_* (EMSCRIPTEN_KEEPALIVE in the C++ side),
 * like the geolocation's and the file-picker's.
 *
 * An Emscripten "JS library" (--js-library): every src/platform/web/library_*.js is linked.
 */
addToLibrary({
  // ---------------------------------------------------------------------------
  // The devices the browser knows (navigator.hid.getDevices) – one text:
  //   "index<TAB>vendorId<TAB>productId<TAB>productName<TAB>opened" per line
  // ---------------------------------------------------------------------------
  fsp_hid_available: function () {
    return (typeof navigator !== 'undefined' && navigator.hid && navigator.hid.getDevices) ? 1 : 0;
  },
  fsp_hid_devices__deps: ['$stringToNewUTF8', '$FSD'],
  fsp_hid_devices: function () {
    if (!fsp_hid_available()) { _fsx_hid_devices_done(stringToNewUTF8('')); return; }
    // (the answer is asynchronous: it comes back through _fsx_hid_devices_done, as the
    //  geolocation's does – the C++ waits on a resolver, not on this return value)
    navigator.hid.getDevices().then(function (devs) {
      let text = '';
      for (let i = 0; i < devs.length; i++) {
        const d = devs[i];
        text += i + '\t' + d.vendorId + '\t' + d.productId + '\t' +
          String(d.productName || '').replace(/[\t\n]/g, ' ') + '\t' + (d.opened ? 1 : 0) + '\n';
      }
      _fsx_hid_devices_done(stringToNewUTF8(text));
    }, function () { _fsx_hid_devices_done(stringToNewUTF8('')); });
    return stringToNewUTF8('');
  },
  // ---------------------------------------------------------------------------
  // Ask the player to choose a device (navigator.hid.requestDevice): a user gesture
  // and the permission prompt are the browser's.  The choice answers through
  // _fsx_hid_devices_done as well (the same shape).
  // ---------------------------------------------------------------------------
  fsp_hid_request__deps: ['$stringToNewUTF8'],
  fsp_hid_request: function () {
    if (!fsp_hid_available()) { _fsx_hid_devices_done(stringToNewUTF8('')); return; }
    navigator.hid.requestDevice({ filters: [] }).then(function (devs) {
      let text = '';
      for (let i = 0; i < devs.length; i++) {
        const d = devs[i];
        text += i + '\t' + d.vendorId + '\t' + d.productId + '\t' +
          String(d.productName || '').replace(/[\t\n]/g, ' ') + '\t' + (d.opened ? 1 : 0) + '\n';
      }
      _fsx_hid_devices_done(stringToNewUTF8(text));
    }, function () { _fsx_hid_devices_done(stringToNewUTF8('')); });
  },
  // ---------------------------------------------------------------------------
  // Open one device by index (of the list fsp_hid_devices gave) and start reading
  // its reports; each report's bytes go to _fsx_hid_report.
  // ---------------------------------------------------------------------------
  fsp_hid_open: function (index) {
    if (!fsp_hid_available()) { _fsx_hid_open_done(0); return; }
    navigator.hid.getDevices().then(function (devs) {
      const d = devs[index];
      if (!d) { _fsx_hid_open_done(0); return; }
      const opened = function () {
        _fsx_hid_open_done(1);
        d.addEventListener('inputreport', function (ev) {
          const b = ev.data;
          const out = _malloc(b.length);
          new Uint8Array(HEAPU8.buffer, out, b.length).set(new Uint8Array(b.buffer, b.byteOffset, b.byteLength));
          _fsx_hid_report(out, b.length, ev.reportId);
          _free(out);
        });
      };
      if (d.opened) opened();
      else d.open().then(opened, function () { _fsx_hid_open_done(0); });
    }, function () { _fsx_hid_open_done(0); });
  },
  // Close the device opened with fsp_hid_open.
  fsp_hid_close: function () {
    if (!fsp_hid_available()) return;
    navigator.hid.getDevices().then(function (devs) {
      for (const d of devs) if (d.opened) d.close();
    }, function () {});
  },
  // The report descriptor of the opened device as text (for a first look at a new
  // device: which byte is which).  Answers through _fsx_hid_descriptor_done.
  fsp_hid_descriptor__deps: ['$stringToNewUTF8'],
  fsp_hid_descriptor: function () {
    if (!fsp_hid_available()) { _fsx_hid_descriptor_done(stringToNewUTF8('')); return; }
    navigator.hid.getDevices().then(function (devs) {
      for (const d of devs) {
        if (d.opened) { _fsx_hid_descriptor_done(stringToNewUTF8(d.reportDescriptor ? String(d.reportDescriptor) : '')); return; }
      }
      _fsx_hid_descriptor_done(stringToNewUTF8(''));
    }, function () { _fsx_hid_descriptor_done(stringToNewUTF8('')); });
  },
});
