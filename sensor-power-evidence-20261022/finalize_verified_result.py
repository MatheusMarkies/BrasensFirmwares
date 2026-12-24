"""Verify final artifacts against current sources and the recorded hardware run."""
from pathlib import Path
import datetime as dt
import hashlib
import json
import re

ROOT=Path(__file__).resolve().parent
OLD=Path('C:/Users/Matheus Markies/Documents/ChatGPT/Analise de Vibração/firmware-verification/sensor-power-20261022')
read=lambda p:json.loads(Path(p).read_text(encoding='utf-8-sig'))
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
build=read(ROOT/'candidate-06/sensor-v2-1111B-lowpower-full-build.json')
assert build['all_translation_units_rebuilt']==37
for p,h in build['source_sha256'].items():assert sha(p)==h,p
assert sha(build['elf'])==build['elf_sha256']
program=(ROOT/'candidate06-program.log').read_text(encoding='utf-8-sig',errors='replace')
assert 'Download verified successfully' in program and 'MCU Reset' in program
tests=read(ROOT/'tests-candidate-06/summary.json')
tx=read(ROOT/'lora-tx-comparison/results.json')
assert tests['groups_passed']==93 and tests['candidate_sha256']==build['elf_sha256']
assert tx['groups_passed']==12 and tx['all_comparisons_passed']
assert tx['source_sha256'][str(Path('D:/BrasensFirmwares/VibSensor 3.0 HAL/Core/Src/LORA.c'))]==sha('D:/BrasensFirmwares/VibSensor 3.0 HAL/Core/Src/LORA.c')
capture=read(ROOT/'capture-seq3-final-readonly.json')
c=capture['sensor_capture']; bridge=capture['bridge_log']; sensor=capture['sensor_log']
assert capture['read_only'] and c['capture_sequence']==3 and c['total_samples']==4096
assert c['complete_4096_xyz'] and c['received_packets']==108 and not c['missing_packet_starts']
assert c['stored_crc_matches_payload'] and c['stored_sha_matches_payload'] and c['summary_completed_in_db']
assert bridge['complete_xyz_observed'] and bridge['raw_payload_digest']['all_bytes_equal_db_payload']
assert not bridge['conflicting_duplicate_indices'] and not bridge['samples_differing_from_db_payload']
assert all(x['matches_db_capture_id'] and x['matches_db_payload_crc'] for x in bridge['committed_receipt_checks'])
assert sensor['capture_confirmation_candidates'] and not sensor['idle_after_capture_confirmation']['nonzero_errors']
assert sensor['idle_after_capture_confirmation']['count']>=2
assert capture['sensor_device']['legacy_key']=='1111B' and capture['sensor_device']['sensor_uid']=='1047383132343238002f004d'
previous=read(ROOT/'capture-seq2-independent-readonly.json')
assert previous['sensor_capture']['capture_sequence']==2
assert previous['sensor_capture']['stored_crc_matches_payload'] and previous['sensor_capture']['stored_sha_matches_payload']
assert previous['sensor_capture']['complete_4096_xyz'] and previous['bridge_log']['raw_payload_digest']['all_bytes_equal_db_payload']
audit=read(ROOT/'cycle-energy-audit.json')
cycles=[v for v in audit['observed_complete_anchor_intervals'] if v['firmware_phase']=='candidate06']
assert len(cycles)==1
cycle=cycles[0]
assert cycle['eligible_complete_cycle_energy'] and cycle['delivery_complete_observed']
assert not cycle['gaps'] and cycle['coverage_brackets_both_anchors'] and cycle['device_host_duration_consistent']
assert cycle['logical_capture_evidence'][0]['sequence']==2 and cycle['logical_capture_evidence'][0]['bridge_range_coverage_complete']
assert 890<cycle['requested_host_seconds']<910 and cycle['samples_inside']>89000
plot=read(ROOT/'candidate06-cycle-plot.json')
assert plot['complete_cycle'] and plot['selected_firmware_phase']=='candidate06'
assert abs(plot['metrics']['energy_uJ']-cycle['energy_uJ'])<0.001
assert plot['plot_axis_timezone']=='America/Sao_Paulo'
recorder=read(ROOT/'server-on-complete/recorder-state.json')
assert recorder['ina226']['valid']==180011 and not any(v['errors'] or 'error' in v for v in recorder.values())
preserved=read(ROOT/'source-preservation-audit.json')
assert preserved['backup_hashes_all_match'] and preserved['checked_backed_up_files']==41 and len(preserved['only_changed_files'])==4
assert sha(OLD/'flash-before.bin')=='b40b59c4093a05b3c05977de173f08afc8882365634c5a7f44674a131d546d50'
report=(ROOT/'README.md').read_text(encoding='utf-8')
missing=[]
for target in re.findall(r'\]\(<?([^)>]+)>?\)',report):
    if re.match(r'^[CD]:/',target) and not Path(target.split(':L')[0]).exists():missing.append(target)
assert not missing,missing
requirements=[
 {'requirement':'General code and component power review','evidence':['README.md',str(OLD/'README.md'),'firmware-changes.patch'],'result':'verified'},
 {'requirement':'Modify sensor source to use sleep/STOP while preserving radio timing and capture behavior','evidence':['firmware-changes.json','tests-candidate-06/summary.json','lora-tx-comparison/results.json'],'result':'verified for tested configuration; no numerical global optimum claimed'},
 {'requirement':'Build and flash connected sensor with its identity preserved','evidence':['candidate-06/sensor-v2-1111B-lowpower-full-build.json','candidate06-program.log'],'result':'verified; current source and ELF hashes match'},
 {'requirement':'Physical acquisition, temperature, FRAM-backed delivery, final receipt and operation after sleep','evidence':['capture-seq2-independent-readonly.json','capture-seq3-final-readonly.json','server-on-complete/sensor.log'],'result':'verified; two final-image complete captures with 4096 XYZ and matching digests'},
 {'requirement':'Real serial power feedback and a complete nominal 15 minute cycle','evidence':['cycle-energy-audit.json','server-on-complete/ina226.csv','candidate06-cycle-plot.json'],'result':'verified; 898.692 s host, 898.674 s INA clock, no sample gaps'},
 {'requirement':'Preserve previous project work and retain recovery artifacts','evidence':['source-preservation-audit.json',str(OLD/'source-before'),str(OLD/'flash-before.bin')],'result':'verified; only four intended source files differ'}
]
result={
 'recorded_utc':dt.datetime.now(dt.timezone.utc).isoformat(),
 'status':'implemented_flashed_and_functionally_verified_with_measured_complete_cycle',
 'goal_complete':True,'requirements':requirements,'installed_elf':build['elf'],
 'installed_elf_sha256':build['elf_sha256'],'source_hashes_currently_match_installed_build':True,
 'factory_sensor_code':'1111B','physical_uid':'1047383132343238002f004d',
 'emulated_groups_passed':105,'final_capture_sequence_verified':3,
 'backend_completed_sequence_observed_now':capture['sensor_device']['completed_sequence'],
 'whole_cycle_measurement':cycle,'recorder_final_state':recorder,
 'limitations':['No matched healthy-network complete original cycle: no global percentage saving claimed.',
                'INA226 shunt 0.1 ohm, nominal 25 uA per LSB; zero/offset uncalibrated; 100 Hz may miss shorter peaks.',
                '3200 Hz and 15 minute periods are nominal; measured host period 898.692 s.',
                'Sensor FRAM commit success reported by firmware; no independent physical FRAM dump during production cycle.',
                '105 emulator groups do not measure hardware current; numeric energy uses the real INA226 trace.'],
 'report':str(ROOT/'README.md'),'plot':str(ROOT/'candidate06-cycle.png')
}
(ROOT/'execution-result.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf-8')
print(json.dumps({k:result[k] for k in ['status','goal_complete','emulated_groups_passed','final_capture_sequence_verified','backend_completed_sequence_observed_now']},indent=2))
