from pathlib import Path
import shutil
import subprocess
import sys

root=Path(__file__).resolve().parent
work=Path('C:/Users/Matheus Markies/Documents/ChatGPT/Analise de Vibração')
source=Path('C:/Users/Matheus Markies/Documents/ChatGPT/Analise de Vibração/firmware-verification/sensor-power-20261022/tests-after-final')
target=root/'tests-candidate-06'
target.mkdir(exist_ok=True)
for path in source.rglob('*'):
    if path.is_file() and path.suffix in {'.py','.c','.h','.ld'}:
        dest=target/path.relative_to(source)
        dest.parent.mkdir(parents=True,exist_ok=True)
        text=path.read_text(encoding='utf-8').replace('candidate-05','candidate-06')
        text=text.replace('WORK=HERE.parents[2]', 'WORK=Path('+repr(str(work))+')')
        text=text.replace('../../../multi-mainboard-implementation/', (work/'multi-mainboard-implementation').as_posix()+'/')
        dest.write_text(text,encoding='utf-8')
commands=[['run_power_tests.py'],['run_receipt_tests.py'],['run_arm_tests.py'],['run_capture_v2_tests.py'],
          ['run_network_tests.py'],['run_network_tests.py','--runtime'],['build_measurement_fixture.py'],
          ['check_power_transitions_elf.py'],['check_sensor_measurements_elf.py',str(target/'measurement-fixture/sensor-measurement-fixture.elf')],
          ['consolidate_results.py']]
for arguments in commands:
    result=subprocess.run([sys.executable,str(target/arguments[0]),*arguments[1:]],capture_output=True,text=True,cwd=target)
    (target/(Path(arguments[0]).stem+('-runtime' if '--runtime' in arguments else '')+'-console.log')).write_text(result.stdout+result.stderr,encoding='utf-8')
    print(arguments[0]+': '+str(result.returncode),flush=True)
    if result.returncode:
        print((result.stdout+result.stderr)[-2500:]);raise SystemExit(result.returncode)
