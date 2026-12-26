# ANSYS Maxwell 2D magnetostatic check of AM Motor Studio radial motors (AEDT 2026 R1).
# Run on the lab computer: ansys261 ed -ng -RunScriptAndExit maxwell_2d.py
# Geometry is drawn here from the same dimensions as the tool (cases.json); mesh and solver are Maxwell's own.
# Torque on magnets + rotor iron at the peak-torque current angle; the value at the opposite current is subtracted to cancel cogging.
import ScriptEnv, json, math, os, time
HERE=os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else "/home/deck/Desktop/AMSTUDIO/checks/ansys"
WORK=os.path.expanduser("~/ansys_tmp/amstudio_maxwell")
if not os.path.isdir(WORK): os.makedirs(WORK)
log=open(WORK+"/log2d.txt","w")
def say(s): log.write(time.strftime("%H:%M:%S ")+str(s)+"\n"); log.flush()
PI=math.pi; MU0=4e-7*PI
try:
    cases=[c for c in json.load(open(HERE+"/cases.json")) if c["topology"]!="axial"]
    only=WORK+"/only.txt"
    if os.path.isfile(only): names=[l.strip() for l in open(only) if l.strip()]; cases=[c for c in cases if c["name"] in names]
    ScriptEnv.Initialize("Ansoft.ElectronicsDesktop"); oDesktop.RestoreWindow()
    P=oDesktop.NewProject(); P.Rename(WORK+"/radial_%d.aedt"%int(time.time()),True)
    DM=P.GetDefinitionManager()
    for n,c in enumerate(cases):
        nm="c%02d"%n
        P.InsertDesign("Maxwell 2D",nm,"Magnetostatic",""); D=P.SetActiveDesign(nm)
        E=D.SetActiveEditor("3D Modeler"); E.SetModelUnits(["NAME:Units Parameter","Units:=","mm","Rescale:=",False])
        D.ChangeProperty(["NAME:AllTabs",["NAME:LocalVariableTab",["NAME:PropServers","LocalVariables"],["NAME:NewProps",["NAME:be","PropType:=","VariableProp","UserDef:=",True,"Value:=","%gdeg"%c["angle"]]]]])
        def mat(name,mu,hc=None):
            a=["NAME:"+name,"CoordinateSystemType:=","Cartesian",["NAME:AttachedData"],["NAME:ModifierData"],"permeability:=","%.8g"%mu]
            if hc: a.append(["NAME:magnetic_coercivity","property_type:=","VectorProperty","Magnitude:=","-%.6fA_per_meter"%hc[0],"DirComp1:=","%.12f"%hc[1],"DirComp2:=","%.12f"%hc[2],"DirComp3:=","0"])
            DM.AddMaterial(a)
        outer=c["topology"]=="outer"; R=c["od"]/2.0; r=c["bore"]/2.0; Q=c["teeth"]; NP=c["poles"]
        mat(nm+"_core",c["mu"]); mat(nm+"_iron",1000)
        def pt(rad,a): return (rad*math.cos(a),rad*math.sin(a))
        def poly(name,segs,material):   # segs: list of ("L",p0,p1) or ("A",p0,pm,p1), closed
            pts=[];sg=[]
            for s in segs:
                k=len(pts); pts+= [s[1]] if s[0]=="L" else [s[1],s[2]]
                sg.append(["NAME:PLSegment","SegmentType:=","Line" if s[0]=="L" else "Arc","StartIndex:=",k,"NoOfPoints:=",2 if s[0]=="L" else 3])
            pts.append(segs[0][1])
            E.CreatePolyline(["NAME:PolylineParameters","IsPolylineCovered:=",True,"IsPolylineClosed:=",True,["NAME:PolylinePoints"]+[["NAME:PLPoint","X:=","%.9fmm"%x,"Y:=","%.9fmm"%y,"Z:=","0mm"] for x,y in pts],["NAME:PolylineSegments"]+sg,
              ["NAME:PolylineXSection","XSectionType:=","None","XSectionOrient:=","Auto","XSectionWidth:=","0mm","XSectionTopWidth:=","0mm","XSectionHeight:=","0mm","XSectionNumSegments:=","0","XSectionBendType:=","Corner"]],
              ["NAME:Attributes","Name:=",name,"Flags:=","","Color:=","(143 175 143)","Transparency:=",0,"PartCoordinateSystem:=","Global","MaterialValue:=","\"%s\""%material,"SolveInside:=",True])
        def disc(name,rad,material):
            E.CreateCircle(["NAME:CircleParameters","IsCovered:=",True,"XCenter:=","0mm","YCenter:=","0mm","ZCenter:=","0mm","Radius:=","%.9fmm"%rad,"WhichAxis:=","Z","NumSegments:=","0"],
              ["NAME:Attributes","Name:=",name,"Flags:=","","Color:=","(200 200 200)","Transparency:=",0.8,"PartCoordinateSystem:=","Global","MaterialValue:=","\"%s\""%material,"SolveInside:=",True])
        def cut(blank,tool): E.Subtract(["NAME:Selections","Blank Parts:=",blank,"Tool Parts:=",tool],["NAME:SubtractParameters","KeepOriginals:=",False])
        ry=r+c["yoke"] if outer else R-c["yoke"]; rt=R if outer else r; e=c["tooth"]/100.0; h=PI/Q; segs=[]; m=5
        for i in range(Q):
            a=2*PI*i/Q; f=lambda k:(ry+(rt-ry)*k/float(m), h*(e+.1*(1-k/float(m))))
            for k in range(m): segs.append(("L",pt(f(k)[0],a-f(k)[1]),pt(f(k+1)[0],a-f(k+1)[1])))
            segs.append(("A",pt(rt,a-h*e),pt(rt,a),pt(rt,a+h*e)))
            for k in range(m,0,-1): segs.append(("L",pt(f(k)[0],a+f(k)[1]),pt(f(k-1)[0],a+f(k-1)[1])))
            segs.append(("A",pt(ry,a+h*(e+.1)),pt(ry,a+h),pt(ry,a+2*h-h*(e+.1))))
        if outer: poly("stator",segs,nm+"_core"); disc("bore",r,"vacuum"); cut("stator","bore")
        else: disc("stator",R,nm+"_core"); poly("hole",segs,"vacuum"); cut("stator","hole")
        g,t,w=c["gap"],c["magnet"],c["wall"]; m0=R+g if outer else r-g-t; m1=m0+t; i0,i1=(m1,m1+w) if outer else (m0-w,m0)
        disc("ring",i1,nm+"_iron"); disc("ringin",i0,"vacuum"); cut("ring","ringin")
        mags=[]; pp=2*PI/NP
        for k in range(NP):
            a=k*pp; b=(-1 if k%2 else 1)*(-1 if outer else 1); q=.42*pp
            mat("%s_m%d"%(nm,k),1.05,(c["br"]/(1.05*MU0),b*math.cos(a),b*math.sin(a)))
            poly("m%d"%k,[("A",pt(m0,a-q),pt(m0,a),pt(m0,a+q)),("L",pt(m0,a+q),pt(m1,a+q)),("A",pt(m1,a+q),pt(m1,a),pt(m1,a-q)),("L",pt(m1,a-q),pt(m0,a-q))],"%s_m%d"%(nm,k)); mags.append("m%d"%k)
        B=D.GetModule("BoundarySetup"); cs=c["cs"]; coils=[]
        for i,co in enumerate(c["coils"]):
            if not co: continue
            a=2*PI*i/Q
            for sd in (1,-1):
                q=[pt(cs["r0"],a+sd*cs["ih"]),pt(cs["r1"],a+sd*cs["ih"]),pt(cs["r1"],a+sd*cs["oh"]),pt(cs["r0"],a+sd*cs["oh"])]; nme="k%d_%s"%(i,"p" if sd>0 else "n")
                poly(nme,[("L",q[j],q[(j+1)%4]) for j in range(4)],"copper"); coils.append(nme)
                B.AssignCurrent(["NAME:I_"+nme,"Objects:=",[nme],"Current:=","%.9g*cos(be-(%ddeg))*1A"%(sd*co["sign"]*c["turns"]*c["Ipk"],120*co["phase"]),"IsPositive:=",True])
        disc("air",1.75*max(R,i1),"vacuum")
        D.SetDesignSettings(["NAME:Design Settings Data","ModelDepth:=","%gmm"%c["stack"],"BackgroundMaterialName:=","vacuum"])
        B.AssignVectorPotential(["NAME:zero","Edges:=",[int(x) for x in E.GetEdgeIDsFromObject("air")],"Value:=","0","CoordinateSystem:=",""])
        D.GetModule("MaxwellParameterSetup").AssignTorque(["NAME:Tq","Is Virtual:=",True,"Coordinate System:=","Global","Axis:=","Z","Is Positive:=",True,"Objects:=",mags+["ring"]])
        D.GetModule("MeshSetup").AssignLengthOp(["NAME:lm","RefineInside:=",True,"Enabled:=",True,"Objects:=",mags+["stator"],"RestrictElem:=",False,"NumMaxElem:=","1000","RestrictLength:=",True,"MaxLength:=","0.6mm"])
        D.GetModule("AnalysisSetup").InsertSetup("Magnetostatic",["NAME:S1","Enabled:=",True,"MaximumPasses:=",14,"MinimumPasses:=",4,"MinimumConvergedPasses:=",2,"PercentRefinement:=",25,"SolveFieldOnly:=",False,"PercentError:=",0.03,"SolveMatrixAtLast:=",True,"UseNonLinearIterNum:=",False,"NonLinearResidual:=",0.0001])
        P.Save()
        D.GetModule("Optimetrics").InsertSetup("OptiParametric",["NAME:P1","IsEnabled:=",True,["NAME:ProdOptiSetupDataV2","SaveFields:=",False,"CopyMesh:=",False,"SolveWithCopiedMeshOnly:=",True],["NAME:StartingPoint"],"Sim. Setups:=",["S1"],
            ["NAME:Sweeps",["NAME:SweepDefinition","Variable:=","be","Data:=","%gdeg %gdeg"%(c["angle"],c["angle"]+180),"OffsetF1:=",False,"Synchronize:=",0]],["NAME:Sweep Operations"],["NAME:Goals"]])
        D.GetModule("Optimetrics").SolveSetup("P1")
        Rp=D.GetModule("ReportSetup"); Rp.CreateReport("T","Magnetostatic","Rectangular Plot","S1 : LastAdaptive",[],["be:=",["All"]],["X Component:=","be","Y Component:=",["Tq.Torque"]],[])
        Rp.ExportToFile("T",WORK+"/T_%s.csv"%c["name"].replace(" ","_").replace("/","-"))
        try: D.ExportConvergence("S1","be='%gdeg'"%c["angle"],WORK+"/conv_%s.txt"%c["name"].replace(" ","_").replace("/","-"))
        except Exception as x: say("no convergence file: "+str(x))
        P.Save(); say("done "+c["name"])
except Exception as x:
    import traceback; say("ERROR "+str(x)); say(traceback.format_exc())
    try: say(oDesktop.GetMessages("","",0))
    except Exception: pass
say("end"); log.close()
