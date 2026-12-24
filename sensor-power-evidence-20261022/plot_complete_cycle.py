"""Render raw complete-cycle power/energy, or an explicitly marked preview.

Run cycle_energy_audit.py first. Never controls serial or target hardware.
"""
from pathlib import Path
import argparse
import datetime as dt
import hashlib
import json
from zoneinfo import ZoneInfo
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.dates as mdates
from cycle_energy_audit import load, timestamp, integrate, integration_segments

ROOT=Path(__file__).resolve().parent
UTC=dt.timezone.utc
BRT=ZoneInfo('America/Sao_Paulo')


def cumulative_energy(records,start,end):
    total=0.0
    times=[start]
    values=[0.0]
    for segment in integration_segments(records,start,end):
        if 'gap' in segment:
            times.append(timestamp(segment['gap']['right_utc']));values.append(np.nan)
            continue
        if 'energy_uJ' not in segment:continue
        total+=segment['energy_uJ']/1e6
        times.append(segment['right_utc'])
        values.append(total)
    return times,np.array(values),total


def verify_audit_prefixes(audit):
    """Allow append-only recording, reject edits/truncation of the audited prefix."""
    sizes=audit.get('source_snapshot_bytes')
    if not sizes:raise SystemExit('Audit lacks snapshot lengths; rerun cycle_energy_audit.py first.')
    verified=[]
    for source,expected_hash in audit['source_sha256_at_read'].items():
        count=sizes[source]
        with Path(source).open('rb') as handle:prefix=handle.read(count)
        if len(prefix)!=count or hashlib.sha256(prefix).hexdigest()!=expected_hash:
            raise SystemExit('Audited source prefix changed or was truncated; rerun audit: '+source)
        verified.append({'path':source,'verified_prefix_bytes':count,'verified_prefix_sha256':expected_hash})
    return verified


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--preview',action='store_true',help='Render latest unfinished cycle with an explicit incomplete label.')
    args=parser.parse_args()
    audit=json.loads((ROOT/'cycle-energy-audit.json').read_text(encoding='utf-8'))
    verified_prefixes=verify_audit_prefixes(audit)
    cycles=[row for row in audit['observed_complete_anchor_intervals'] if row['eligible_complete_cycle_energy']]
    if cycles:
        cycle=cycles[-1]
        complete=True
        start,end=timestamp(cycle['from_utc']),timestamp(cycle['to_utc'])
    elif args.preview:
        starts=[row for row in audit['events'] if row['kind']=='capture_start']
        if not starts:raise SystemExit('No capture-start marker available.')
        marker=starts[-1]
        start,end=timestamp(marker['utc']),timestamp(audit['last_ina_utc'])
        cycle={'firmware_phase':marker['firmware_phase'],'boot_id':marker['boot_id'],
               'final_receipts_inside':[row['utc'] for row in audit['events'] if
                   row['kind']=='final_receipt' and start<timestamp(row['utc'])<end]}
        complete=False
    else:
        print(json.dumps({'status':'waiting_for_two_capture_starts_in_same_boot_and_final_receipt',
                          'last_ina_utc':audit['last_ina_utc']}))
        return
    records,_,_,fresh_hashes,_,fresh_details=load(with_details=True)
    rows=[row for row in records if start<=row[0]<=end]
    if len(rows)<2:raise SystemExit('Insufficient samples inside selected cycle.')
    metrics=integrate(records,start,end)
    if complete and (metrics['gaps'] or not metrics['device_host_duration_consistent'] or
                     metrics['boundary_timestamp_ambiguity_ms'] or fresh_details['host_utc_regressions'] or
                     not (records[0][0]<=start and records[-1][0]>=end)):
        raise SystemExit('Fresh source snapshot fails full-cycle coverage; rerun audit before plotting.')
    times=[row[0] for row in rows]
    powers=np.array([row[4]/1000.0 for row in rows])
    cumulative_times,cumulative,cumulative_total=cumulative_energy(records,start,end)
    assert abs(cumulative_total-metrics['energy_uJ']/1e6)<1e-8
    phase=cycle['firmware_phase']
    stem=f'{phase}-cycle'+('' if complete else '-preview')
    output=ROOT/(stem+'.png')
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,
                         'axes.spines.top':False,'axes.spines.right':False,
                         'axes.labelcolor':'#263b48','text.color':'#163341'})
    fig,axes=plt.subplots(3,1,figsize=(13,10),constrained_layout=True)
    color='#087e8b'
    axes[0].plot(times,powers,color=color,linewidth=.55,alpha=.8)
    axes[0].axhline(0,color='#647482',linewidth=.5)
    axes[0].set_ylabel('Potencia medida (mW)')
    axes[0].set_title('Janela inteira: valores brutos a aproximadamente 100 Hz',loc='left',fontsize=11)
    axes[0].set_xlim(start,end)
    receipt_times=[timestamp(value) for value in cycle['final_receipts_inside']]
    for index,receipt in enumerate(receipt_times):
        for axis in (axes[0],axes[2]):
            axis.axvline(receipt,color='#d27735',linestyle='--',linewidth=.9,
                         label='Recibo final persistido' if index==0 else None)
    if receipt_times:axes[0].legend(frameon=False,loc='upper right',fontsize=9)
    zoom_end=min(end,(receipt_times[0]+dt.timedelta(seconds=2)) if receipt_times else start+dt.timedelta(seconds=140))
    zoom=[index for index,when in enumerate(times) if when<=zoom_end]
    axes[1].plot([times[index] for index in zoom],powers[zoom],color=color,linewidth=.65)
    axes[1].axhline(0,color='#647482',linewidth=.5)
    axes[1].set_xlim(start,zoom_end)
    axes[1].set_ylabel('Potencia medida (mW)')
    axes[1].set_title('Aquisicao e entrega: pulsos e leituras negativas preservados',loc='left',fontsize=11)
    axes[2].plot(cumulative_times,cumulative,color='#394c82',linewidth=1.3)
    axes[2].set_xlim(start,end)
    axes[2].set_ylabel('Energia acumulada (J)')
    axes[2].set_xlabel('Horario em 22/10/2026 - America/Sao_Paulo (UTC - 3 h)')
    for axis in axes:
        axis.grid(axis='both',color='#dce3e7',linewidth=.6)
        axis.xaxis.set_major_formatter(mdates.DateFormatter('%H:%M:%S',tz=BRT))
    flag='CICLO COMPLETO' if complete else 'PREVIA - CICLO AINDA INCOMPLETO'
    headline=f'{phase} | {flag} | boot {cycle["boot_id"]}'
    fig.suptitle(headline,fontsize=16,fontweight='bold')
    subtitle=(f'{metrics["covered_device_seconds"]:.3f} s medidos | '
              f'{metrics["charge_uAh"]:.3f} uAh | {metrics["energy_uJ"]/1e6:.4f} J | '
              f'I media {metrics["weighted_mean_uA"]/1000:.4f} mA\n'
              f'Shunt 0,1 ohm; INA226; placa inteira. Sem corte de picos/negativos. '
              f'{len(metrics["gaps"])} lacunas de tempo ESP. '
              'Sem comparacao global de economia do firmware.')
    axes[2].text(0,-.28,subtitle,transform=axes[2].transAxes,fontsize=9,va='top',color='#415565')
    fig.savefig(output,dpi=170,facecolor='white')
    plt.close(fig)
    provenance={'output':str(output),'complete_cycle':complete,'selected_firmware_phase':phase,
                'boot_id':cycle['boot_id'],'from_utc':start.isoformat(),'to_utc':end.isoformat(),
                'metrics':metrics,'source_snapshot_audit':str(ROOT/'cycle-energy-audit.json'),
                'verified_audit_prefixes':verified_prefixes,
                'plotted_source_sha256_at_read':fresh_hashes,**fresh_details,
                'cumulative_curve_final_energy_J':cumulative_total,
                'plot_axis_timezone':'America/Sao_Paulo',
                'raw_and_integration_timestamp_timezone':'UTC',
                'raw_points_plotted':len(rows),'raw_values_clipped_or_filtered':False,
                'firmware_saving_vs_original_demonstrated':False}
    (ROOT/(stem+'-plot.json')).write_text(json.dumps(provenance,indent=2),encoding='utf-8')
    print(json.dumps({key:provenance[key] for key in ('output','complete_cycle','from_utc','to_utc','raw_points_plotted')},indent=2))


if __name__=='__main__':main()
