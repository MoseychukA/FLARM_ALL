"""Linear envelope-filter model, NOT an RF/AD8310 behavioural simulation.
Only numpy + reportlab are required. Times in seconds, capacitors in farads.
"""
from pathlib import Path
import json
import numpy as np

ROOT = Path(__file__).resolve().parent

def constants(r4=499., r5=499., r18=1000., c13=10e-12,
              c32=120e-12, c33=39e-12, pcb1=2e-12, pcb2=4e-12, pcb_bfin=.5e-12):
    rs = r4*r5/(r4+r5)
    ca, cb = c32+pcb1, c33+pcb2
    a = rs*ca+(rs+r18)*cb
    b = rs*r18*ca*cb
    taus = np.r_[3000*(c13+2.1e-12+pcb_bfin), np.roots([1., -a, b])]
    assert np.all(np.isreal(taus)) and np.all(taus>0)
    return np.sort(taus.real), r5/(r4+r5)

def step(t, taus):
    t = np.asarray(t)
    y = np.ones_like(t, dtype=float)
    for i, tau in enumerate(taus):
        coeff = tau**(len(taus)-1) / np.prod(tau-np.delete(taus, i))
        y -= coeff*np.exp(-np.maximum(t,0)/tau)
    return np.where(t>=0,y,0.)

def magnitude(f, taus):
    return np.prod(1/np.sqrt(1+(2*np.pi*np.asarray(f)[...,None]*taus)**2),axis=-1)

def crossing(t,y,level,rising=True):
    idx = np.where((y[:-1]<level)&(y[1:]>=level) if rising else (y[:-1]>=level)&(y[1:]<level))[0]
    if not len(idx):return float('nan')
    i=int(idx[0]);return float(t[i]+(level-y[i])*(t[i+1]-t[i])/(y[i+1]-y[i]))

def metrics(taus):
    t=np.arange(0,2e-6,.25e-9)
    y=step(t,taus);p=y-step(t-.5e-6,taus)
    lo,hi=1e4,1e8
    for _ in range(45):
        mid=np.sqrt(lo*hi)
        if magnitude(mid,taus)>2**-.5:lo=mid
        else:hi=mid
    widths={}
    for q in [.2,.5,.8]:
        up=crossing(t,p,q);down=crossing(t,p,q,False)
        widths[str(q)]={'rise_ns':up*1e9,'width_ns':(down-up)*1e9}
    return dict(fc_MHz=(lo+hi)/2e6, attenuation_5MHz_dB=float(-20*np.log10(magnitude(5e6,taus))),
                attenuation_10MHz_dB=float(-20*np.log10(magnitude(10e6,taus))),
                rise_10_90_ns=(crossing(t,y,.9)-crossing(t,y,.1))*1e9,
                peak_500ns=float(max(p)), residual_after_500ns_gap=float(step(np.array([1e-6]),taus)[0]-step(np.array([.5e-6]),taus)[0]),
                widths=widths,taus_ns=(taus*1e9).tolist())

def run():
    tc,gain=constants();tb=np.array([3000*(22e-12+2.1e-12),249.5*4e-12])
    mc,mb=metrics(tc),metrics(tb)
    # Reproducible Monte Carlo sensitivity study, not production limits.
    rng=np.random.default_rng(1090);cases=[]
    for _ in range(1000):
        tau,g=constants(r4=499*rng.uniform(.99,1.01),r5=499*rng.uniform(.99,1.01),r18=1000*rng.uniform(.99,1.01),
                        c13=rng.uniform(9.5,10.5)*1e-12,c32=120e-12*rng.uniform(.95,1.05),c33=39e-12*rng.uniform(.95,1.05),
                        pcb1=rng.uniform(1,4)*1e-12,pcb2=rng.uniform(2,8)*1e-12,pcb_bfin=rng.uniform(0,1)*1e-12)
        m=metrics(tau);cases.append([m['fc_MHz'],m['attenuation_10MHz_dB'],m['rise_10_90_ns'],m['peak_500ns'],g])
    arr=np.array(cases)
    bounds={key:[float(arr[:,i].min()),float(arr[:,i].max())] for i,key in enumerate(['fc_MHz','attenuation_10MHz_dB','rise_10_90_ns','peak_500ns','DC_gain'])}
    result={'model':'linear three-real-pole envelope filter; ideal AD8310 output driver; no RF/IF/noise/log-detector/transistor simulation',
            'nominal':mc,'revB_reference':mb,'dc_gain':gain,'OFLT_corner_Hz':1/(2*np.pi*2625*1e-9),
            'sensitivity_1000_uniform_cases_seed_1090':bounds,
            'assumptions':{'R4_R5_R18':'1%', 'C13':'10 pF +/- 0.5 pF','C32_C33':'5%',
                           'BFIN_board_pF':[0,1], 'ENV_DIV_board_pF':[1,4], 'CMP_SIG_input_plus_board_pF':[2,8],
                           'internal_AD8310_R_C':'fixed 3 kohm and 2.1 pF; their manufacturing/temperature variation is NOT included',
                           'input_pulse':'ideal positive 500 ns envelope increment over fixed baseline; normalized to final DC gain',
                           'threshold':'ideal, no comparator offset/hysteresis or delay'}}
    assert mc['attenuation_10MHz_dB']>mb['attenuation_10MHz_dB']+10
    assert mc['peak_500ns']>.99 and mc['rise_10_90_ns']<210
    assert abs(mc['widths']['0.5']['width_ns']-500)<2
    (ROOT/'ADSB_R820T2_ModuleBase_revC_filter_results.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    return result

def plot_drawing(which):
    from reportlab.graphics.shapes import Drawing, String
    from reportlab.graphics.charts.lineplots import LinePlot
    from reportlab.lib.colors import HexColor
    d=Drawing(520,230);p=LinePlot();p.x=48;p.y=38;p.width=453;p.height=164
    tc,_=constants();tb=np.array([3000*24.1e-12,249.5*4e-12])
    if which=='frequency':
        x=np.linspace(-1,1.7,350);f=1e6*10**x
        p.data=[list(zip(x,20*np.log10(magnitude(f,tb)))),list(zip(x,20*np.log10(magnitude(f,tc))))]
        p.xValueAxis.valueMin=-1;p.xValueAxis.valueMax=1.7;p.xValueAxis.valueSteps=[-1,0,.30103,.69897,1,1.30103,1.69897]
        p.xValueAxis.labelTextFormat=lambda x: f'{10**x:g}' if x in [-1,0,1] else f'{10**x:.0f}'
        p.yValueAxis.valueMin=-65;p.yValueAxis.valueMax=0;p.yValueAxis.valueSteps=[-60,-40,-20,0]
        title='АЧХ, дБ относительно передачи на постоянном токе';xlabel='Частота, МГц (логарифмическая шкала)'
    else:
        x=np.linspace(0,1.25,500);t=x*1e-6
        p.data=[list(zip(x,step(t,tb)-step(t-.5e-6,tb))),list(zip(x,step(t,tc)-step(t-.5e-6,tc))),[(0,0),(0,1),(.5,1),(.5,0),(1.25,0)]]
        p.xValueAxis.valueMin=0;p.xValueAxis.valueMax=1.25;p.xValueAxis.valueSteps=[0,.25,.5,.75,1,1.25]
        p.yValueAxis.valueMin=0;p.yValueAxis.valueMax=1.05;p.yValueAxis.valueSteps=[0,.25,.5,.75,1]
        p.lines[2].strokeColor=HexColor('#9AA6AE');p.lines[2].strokeDashArray=[2,3]
        title='Отклик на импульс 0.5 мкс, нормированная амплитуда';xlabel='Время, мкс'
    p.lines[0].strokeColor=HexColor('#C06A20');p.lines[0].strokeWidth=1.5
    p.lines[1].strokeColor=HexColor('#126279');p.lines[1].strokeWidth=1.8
    for axis in [p.xValueAxis,p.yValueAxis]:axis.labels.fontName='Arial';axis.labels.fontSize=8;axis.visibleGrid=1;axis.gridStrokeColor=HexColor('#E4E8EB')
    d.add(p);d.add(String(48,218,title,fontName='ArialB',fontSize=10));d.add(String(150,8,xlabel,fontName='Arial',fontSize=9))
    d.add(String(345,184,'Rev B',fontName='Arial',fontSize=10,fillColor=HexColor('#C06A20')))
    d.add(String(417,184,'Rev C',fontName='Arial',fontSize=10,fillColor=HexColor('#126279')))
    return d

if __name__=='__main__':
    data=run();print(json.dumps(data,ensure_ascii=False,indent=2))
