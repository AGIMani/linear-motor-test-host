"""Offline firmware replacement and OTA-identity checks; no CAN or serial access."""
import copy
import hashlib
import json
import os
from pathlib import Path
import struct
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'tools')]
from prod_firmware import (FirmwareCatalog, OTA_SLOT_BASES, OTA_SLOT_BYTES, _ota_bridge,
                           assess_ota_receipt, create_ota_request, ota_request_images_match)
from prod_sequence_ui import SequencePanel


class DirectoryUpdateTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='firmware_directory_offline_')
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.directory = self.root/'统一测试固件'
        self.directory.mkdir()
        self.catalog = FirmwareCatalog(self.root)
        self.request_path = self.root/'bridge/production_bridge/request.json'
        for small in (False, True):
            for slot in ('A','B'):
                self.replace_image(slot, small=small)

    def image_path(self, slot, small=False):
        return self.directory/('LinearMotor'+slot+('_S' if small else '')+'.bin')

    def replace_image(self, slot, *, small=False, generation=1):
        data = struct.pack('<II', 0x20008000, OTA_SLOT_BASES[slot]+0x101)+bytes([generation])*504
        path = self.image_path(slot, small)
        path.write_bytes(data)
        return path

    def request(self, small=False):
        return create_ota_request('unified', small=small, node=2 if small else 3, channel='0',
                                  serial='DIRECTORY_TEST', request_path=self.request_path, catalog=self.catalog)

    def receipt(self, request, *, slot='A', version=0x01008005):
        bridge = _ota_bridge()
        attempt = bridge.begin_attempt(request['request_path'], node=request['node'], channel=request['channel'],
                                        path_a=request['images']['A']['path'], path_b=request['images']['B']['path'])
        path = Path(request['images'][slot]['path'])
        proof = bridge.verify_selected_image(attempt, slot=slot, path=path, image=path.read_bytes())
        app = dict(node_id=request['node'], active_slot=0 if slot=='A' else 1,
                   version=version, in_bootloader=False)
        return bridge.publish_receipt(attempt, metadata=proof, target_slot=slot, app=app,
                                       boot_ok=True, can_released=True)

    def harness(self, request, receipt):
        h = SequencePanel()
        h._init_sequence()
        h.simulate = h.busy = h.closing = h.destroyed = h.fault_latched = False
        h.motor = NS(get=lambda:str(request['node']))
        h.channel = NS(get=lambda:request['channel'])
        h.serial = NS(get=lambda:request['serial'])
        h._profile_key = lambda:'small' if request['small'] else 'large'
        h.recipe = lambda:dict(serial=request['serial'], motor_id=request['node'], profile=h._profile_key())
        h.sequence = NS(current='hall', phase='waiting', active=True)
        h.sequence_power = NS(get=lambda:True)
        h.can = NS(client=object(), motor_id=request['node'], channel=request['channel'],
                   latest_sample=lambda:NS(t=time.monotonic(), packet={'telemetry_format':'TLM3'}),
                   verify_preflight_shutdown=Mock(return_value={'output_disabled_verified':True}))
        h.motor_connected = lambda:True
        h.log = Mock()
        h._sequence_restore_hall_capture = Mock()
        h._sequence_reset_alignment_preparation = Mock()
        h._sequence_reject_version = Mock()
        h._sequence_prepare_ota_safe = Mock()
        h._sequence_start_ota = Mock()
        h._sequence_fail = Mock()
        h._sequence_ota_path = lambda:self.root/'bridge/LinearMotor_OTA.pyw'
        h._sequence_read_version = Mock()
        def background(action, done):
            try:value = action()
            except Exception as exc:done(None, str(exc))
            else:done(value, '')
        h._background = background
        self.set_verified(h, request, receipt)
        return h

    def set_verified(self, h, request, receipt):
        h.sequence_ota_request = request
        h.sequence_receipt = receipt
        connection = (id(h.can.client), request['node'], request['channel'])
        h.sequence_version = (connection, dict(receipt['app']))
        h.sequence_version_scope = h._sequence_firmware_scope('hall')
        h.sequence_version_checked_at = time.monotonic()
        h.sequence_post_ota_safe = (connection, request['request_id'])

    def test_existing_package_variants_have_valid_slot_vectors(self):
        for image in FirmwareCatalog().images('unified'):
            self.assertTrue(image.locally_valid, image.error)
            self.assertEqual(image.manifest_status, 'current')

    def test_stale_missing_or_malformed_manifest_does_not_require_user_changes(self):
        manifest = self.directory/'build_manifest.json'
        for content in (None, '{', json.dumps({'targets':[{'file':'LinearMotorA.bin','sha256':'0'*64,
                                                        'bytes':1,'errors':2}]})):
            with self.subTest(content=content):
                if content is None:
                    if manifest.exists():manifest.unlink()
                else:manifest.write_text(content, encoding='utf-8')
                request = self.request()
                self.assertTrue(ota_request_images_match(request))
                self.assertEqual(manifest.read_text(encoding='utf-8') if manifest.exists() else None, content)

    def test_replacement_with_same_size_and_mtime_is_detected_by_bytes(self):
        request = self.request()
        path = self.image_path('A')
        old = path.stat()
        self.replace_image('A', generation=2)
        os.utime(path, ns=(old.st_atime_ns, old.st_mtime_ns))
        self.assertFalse(ota_request_images_match(request))
        self.assertEqual(assess_ota_receipt(request).status, 'files_changed')
        fresh = self.request()
        self.assertNotEqual(request['request_id'], fresh['request_id'])
        self.assertEqual(fresh['images']['A']['sha256'], hashlib.sha256(path.read_bytes()).hexdigest())

    def test_unchanged_bytes_do_not_invalidate_request(self):
        request = self.request()
        self.receipt(request)
        self.replace_image('A')
        self.replace_image('B')
        self.assertTrue(assess_ota_receipt(request).can_start)

    def test_unused_slot_change_invalidates_success_receipt(self):
        request = self.request()
        self.receipt(request, slot='A')
        self.assertTrue(assess_ota_receipt(request).can_start)
        self.replace_image('B', generation=2)
        assessment = assess_ota_receipt(request)
        self.assertFalse(assessment.can_start)
        self.assertEqual(assessment.status, 'files_changed')

    def test_other_motor_variant_does_not_invalidate_current_pair(self):
        request = self.request(small=True)
        self.receipt(request, version=0x01018006)
        self.replace_image('A', small=False, generation=2)
        self.replace_image('B', small=False, generation=2)
        self.assertTrue(assess_ota_receipt(request).can_start)
        self.replace_image('A', small=True, generation=2)
        self.assertEqual(assess_ota_receipt(request).status, 'files_changed')

    def test_missing_empty_oversize_and_wrong_slot_never_create_request(self):
        path = self.image_path('A')
        for data in (None, b'', b'abc', b'x'*(OTA_SLOT_BYTES+1), self.image_path('B').read_bytes(),
                     struct.pack('<II', 0x20008000, OTA_SLOT_BASES['A']+0x100)+b'x'*504):
            with self.subTest(size=None if data is None else len(data)):
                if data is None:path.unlink()
                else:path.write_bytes(data)
                with self.assertRaises(ValueError):self.request()
                self.assertFalse(self.request_path.exists())

    def test_original_firmware_manifest_validation_is_unchanged(self):
        original = self.root/'原版固件'
        original.mkdir()
        (original/'LinearMotorA.bin').write_bytes(self.image_path('A').read_bytes())
        (original/'build_manifest.json').write_text(json.dumps({'targets':[
            {'file':'LinearMotorA.bin', 'bytes':512, 'sha256':'0'*64}]}), encoding='utf-8')
        image = self.catalog.image('original')
        self.assertFalse(image.locally_valid)
        self.assertEqual(image.manifest_status, 'mismatch')

    def test_changed_file_cannot_pass_pending_attempt_or_in_memory_verification(self):
        request = self.request()
        self.replace_image('A', generation=2)
        bridge = _ota_bridge()
        with self.assertRaisesRegex(ValueError, '准备后发生变化'):
            bridge.begin_attempt(request['request_path'], node=request['node'], channel=request['channel'],
                                 path_a=request['images']['A']['path'], path_b=request['images']['B']['path'])
        with self.assertRaisesRegex(ValueError, '实际烧录文件'):
            bridge.verify_selected_image(request, slot='A', path=self.image_path('A'), image=self.image_path('A').read_bytes())

    def test_real_ota_failure_and_cancel_are_not_reclassified_as_file_update(self):
        request = self.request()
        bridge = _ota_bridge()
        attempt = bridge.begin_attempt(request['request_path'], node=request['node'], channel=request['channel'],
                                       path_a=request['images']['A']['path'], path_b=request['images']['B']['path'])
        bridge.fail_attempt(attempt, 'CRC failed')
        self.replace_image('A', generation=2)
        self.assertEqual(assess_ota_receipt(request).status, 'failed')
        bridge.cancel_request(request)
        assessment = assess_ota_receipt(request)
        self.assertFalse(assessment.can_start)
        self.assertNotEqual(assessment.status, 'files_changed')

    def test_new_version_is_accepted_only_after_exact_flash_receipt_and_live_readback(self):
        for small, version in ((False,0x01008006), (True,0x01018007), (False,0x02010101)):
            with self.subTest(small=small,version=version):
                request = self.request(small)
                receipt = self.receipt(request, version=version)
                h = self.harness(request, receipt)
                h.sequence_post_ota_safe = None
                self.assertFalse(h._sequence_firmware_ready('hall')[0])
                h.can.verify_preflight_shutdown.assert_called_once_with(*h.sequence_version)
                ok, reason = h._sequence_firmware_ready('hall')
                self.assertTrue(ok, reason)
                self.assertTrue(h._sequence_firmware_permit_valid('hall'))
                h._sequence_start_ota.assert_not_called()

    def test_mismatched_live_app_node_slot_and_old_telemetry_still_block(self):
        request = self.request()
        receipt = self.receipt(request, version=0x01008006)
        for mode in ('version','slot','node','boot','telemetry','stale'):
            with self.subTest(mode=mode):
                h = self.harness(request, receipt)
                if mode=='version':h.sequence_version[1]['version'] += 1
                elif mode=='slot':h.sequence_version[1]['active_slot'] = 1
                elif mode=='node':h.sequence_version[1]['node_id'] = 2
                elif mode=='boot':h.sequence_version[1]['in_bootloader'] = True
                elif mode=='telemetry':h.can.latest_sample=lambda:NS(t=time.monotonic(),packet={'telemetry_format':'TLM2'})
                else:h.can.latest_sample=lambda:NS(t=time.monotonic()-2,packet={'telemetry_format':'TLM3'})
                self.assertFalse(h._sequence_firmware_ready('hall')[0])
                self.assertIsNone(h.sequence_firmware_permit)
                h._sequence_start_ota.assert_not_called()

    def test_replacement_recreates_request_without_restart_or_manual_confirmation(self):
        request = self.request()
        h = self.harness(request, self.receipt(request))
        self.assertTrue(h._sequence_firmware_ready('hall')[0])
        self.replace_image('A', generation=2)
        self.replace_image('B', generation=2)
        self.assertFalse(h._sequence_firmware_permit_valid('hall'))
        self.assertFalse(h._sequence_firmware_ready('hall')[0])
        self.assertIsNone(h.sequence_ota_request)
        with patch('prod_firmware.FirmwareCatalog', return_value=self.catalog):
            self.assertFalse(h._sequence_firmware_ready('hall')[0])
        fresh = h.sequence_ota_request
        self.assertNotEqual(fresh['request_id'], request['request_id'])
        self.assertTrue(ota_request_images_match(fresh))
        self.assertFalse(h._sequence_firmware_ready('hall')[0])
        h._sequence_prepare_ota_safe.assert_called_once_with(fresh)
        new_receipt = self.receipt(fresh, version=0x01008006)
        self.set_verified(h, fresh, new_receipt)
        self.assertTrue(h._sequence_firmware_ready('hall')[0])
        self.assertTrue(h._sequence_firmware_permit_valid('hall'))

    def test_update_preserves_pending_automatic_zero_intent(self):
        request = self.request()
        h = self.harness(request, self.receipt(request))
        pending = {'reusable_request_id':request['request_id']}
        h.auto_zero_preparation = pending
        self.replace_image('A', generation=2)
        self.assertFalse(h._sequence_firmware_ready('hall')[0])
        self.assertIs(h.auto_zero_preparation, pending)
        self.assertIsNone(h.sequence_ota_request)

    def test_active_ota_and_running_measurement_are_not_restarted(self):
        request = self.request()
        h = self.harness(request, self.receipt(request))
        self.replace_image('A', generation=2)
        h.sequence_ota_process = object()
        self.assertFalse(h._sequence_firmware_ready('hall')[0])
        self.assertIs(h.sequence_ota_request, request)
        h._sequence_prepare_ota_safe.assert_not_called()
        h._sequence_start_ota.assert_not_called()
        h.sequence_ota_process = None
        h.sequence.phase = 'running'
        h._sequence_render = Mock()
        h._sequence_firmware_ready = Mock()
        h.after = Mock()
        h._sequence_tick()
        h._sequence_firmware_ready.assert_not_called()

    def test_no_success_from_local_file_hash_or_matching_version_alone(self):
        request = self.request()
        self.assertTrue(ota_request_images_match(request))
        assessment = assess_ota_receipt(request)
        self.assertFalse(assessment.can_start)
        self.assertEqual(assessment.status, 'pending')
        receipt = self.receipt(request)
        # A success receipt copied from another request still cannot release it.
        fresh = self.request()
        Path(fresh['receipt_path']).write_text(json.dumps(receipt), encoding='utf-8')
        self.assertFalse(assess_ota_receipt(fresh).can_start)


if __name__ == '__main__':
    unittest.main(verbosity=2)
