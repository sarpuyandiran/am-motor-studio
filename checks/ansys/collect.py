# Collects Maxwell torque files into maxwell_results.csv. Run: python3 collect.py
import json,os,csv
W=os.path.expanduser("~/ansys_tmp/amstudio_maxwell"); H=os.path.dirname(os.path.abspath(__file__))
tool3d={}
for r in csv.DictReader(open(H+"/../benchmark_v42.csv")):
    if r["topology"]=="axial": tool3d[(r["teeth"],r["poles"],float(r["gap"]),float(r["mu"]),float(r["tooth"]),r["turns"],float(r["magnet"]))]=float(r["fem"])/(int(r["turns"]))
out=[]
for c in json.load(open(H+"/cases.json")):
    tag=c["name"].replace(" ","_").replace("/","-")
    for suf in ("","_fine"):
        f="%s/T_%s%s.csv"%(W,tag,suf)
        if not os.path.isfile(f): continue
        v=[float(l.split(",")[1]) for l in open(f).read().split("\n")[1:3] if l.strip()]
        a,b=(v[0],-v[0]) if len(v)==1 else v   # finer-mesh run: one current direction only
        m=abs(a-b)/2; el=""
        g="%s/conv_%s%s.txt"%(W,tag,suf)
        if os.path.isfile(g): el=[l for l in open(g).read().split("\n") if l.count("|")>=4][-1].split("|")[1].strip()
        fem=c["fem"]
        if fem is None: fem=next((v*c["turns"] for k,v in tool3d.items() if k[:4]==(str(c["teeth"]),str(c["poles"]),float(c["gap"]),float(c["mu"])) and k[4]==c["tooth"] and k[6]==c["magnet"]),None)
        out.append(dict(design=c["name"]+(" (finer mesh)" if suf else ""),maxwell_Nm=round(m,6),live_Nm=round(c["live0"],6),tool_fem_Nm=round(fem,6),circuit_Nm=round(c["circuit"],6),live_pct=round(100*(c["live0"]/m-1),1),tool_fem_pct=round(100*(fem/m-1),1),circuit_pct=round(100*(c["circuit"]/m-1),1),maxwell_offset_Nm=round((a+b)/2,6),elements=el))
w=csv.DictWriter(open(H+"/maxwell_results.csv","w"),out[0].keys()); w.writeheader(); w.writerows(out)
for o in out: print(*o.values(),sep=" | ")
