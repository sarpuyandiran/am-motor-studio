# ANSYS Maxwell 3D magnetostatic check of AM Motor Studio axial-flux motors, with coil current (AEDT 2026 R1).
# Run on the lab computer: ansys261 ed -ng -RunScriptAndExit maxwell_3d_axial.py
# Full motor, no symmetry. Torque on magnets + rotor iron at the peak-torque current angle, minus the value at the opposite current.
import ScriptEnv, json, math, os, time
HERE=os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else "/home/deck/Desktop/AMSTUDIO/checks/ansys"
WORK=os.path.expanduser("~/ansys_tmp/amstudio_maxwell")
if not os.path.isdir(WORK): os.makedirs(WORK)
log=open(WORK+"/log3d.txt","w")
def say(s): log.write(time.strftime("%H:%M:%S ")+str(s)+"\n"); log.flush()
PI=math.pi; MU0=4e-7*PI
try:
    cases=[c for c in json.load(open(HERE+"/cases.json")) if c["topology"]=="axial"]
    fine=os.path.isfile(WORK+"/fine.txt")   # mesh check (needs over 15 GB for both current directions): smaller elements in teeth and magnets, tighter energy error
    only=WORK+"/only3d.txt"
    if os.path.isfile(only): names=[l.strip() for l in open(only) if l.strip()]; cases=[c for c in cases if c["name"] in names]
    ScriptEnv.Initialize("Ansoft.ElectronicsDesktop"); oDesktop.RestoreWindow()
    P=oDesktop.NewProject(); P.Rename(WORK+"/axial_%d.aedt"%int(time.time()),True); DM=P.GetDefinitionManager()
    for n,c in enumerate(cases):
        nm="a%02d"%n; P.InsertDesign("Maxwell 3D",nm,"Magnetostatic",""); D=P.SetActiveDesign(nm)
        E=D.SetActiveEditor("3D Modeler"); E.SetModelUnits(["NAME:Units Parameter","Units:=","mm","Rescale:=",False])
        D.ChangeProperty(["NAME:AllTabs",["NAME:LocalVariableTab",["NAME:PropServers","LocalVariables"],["NAME:NewProps",["NAME:be","PropType:=","VariableProp","UserDef:=",True,"Value:=","%gdeg"%c["angle"]]]]])
        def mat(name,mu,z=0):
            a=["NAME:"+name,"CoordinateSystemType:=","Cartesian",["NAME:AttachedData"],["NAME:ModifierData"],"permeability:=","%.8g"%mu]
            if z: a.append(["NAME:magnetic_coercivity","property_type:=","VectorProperty","Magnitude:=","-%.6fA_per_meter"%(c["br"]/(1.05*MU0)),"DirComp1:=","0","DirComp2:=","0","DirComp3:=","%d"%z])
            DM.AddMaterial(a)
        mat(nm+"_core",c["mu"]); mat(nm+"_iron",1000); mat(nm+"_N",1.05,1); mat(nm+"_S",1.05,-1)
        R=c["od"]/2.0; r=c["bore"]/2.0; Q=c["teeth"]; NP=c["poles"]; cs=c["cs"]; y=c["yoke"]; hs=c["stack"]; z1=y+hs; z2=z1+c["gap"]; z3=z2+c["magnet"]; z4=z3+c["wall"]
        def at(name,m,tr=0): return ["NAME:Attributes","Name:=",name,"Flags:=","","Color:=","(143 175 143)","Transparency:=",tr,"PartCoordinateSystem:=","Global","MaterialValue:=","\"%s\""%m,"SolveInside:=",True]
        def cyl(name,rad,z,h,m): E.CreateCylinder(["NAME:CylinderParameters","XCenter:=","0mm","YCenter:=","0mm","ZCenter:=","%.9fmm"%z,"Radius:=","%.9fmm"%rad,"Height:=","%.9fmm"%h,"WhichAxis:=","Z","NumSides:=","0"],at(name,m))
        def cut(a,b): E.Subtract(["NAME:Selections","Blank Parts:=",a,"Tool Parts:=",b],["NAME:SubtractParameters","KeepOriginals:=",False])
        def line(name,pts,arcs,m,z):   # closed sheet
            E.CreatePolyline(["NAME:PolylineParameters","IsPolylineCovered:=",True,"IsPolylineClosed:=",True,["NAME:PolylinePoints"]+[["NAME:PLPoint","X:=","%.9fmm"%p[0],"Y:=","%.9fmm"%p[1],"Z:=","%.9fmm"%(p[2] if len(p)>2 else z)] for p in pts],
              ["NAME:PolylineSegments"]+arcs,["NAME:PolylineXSection","XSectionType:=","None","XSectionOrient:=","Auto","XSectionWidth:=","0mm","XSectionTopWidth:=","0mm","XSectionHeight:=","0mm","XSectionNumSegments:=","0","XSectionBendType:=","Corner"]],at(name,m))
        def sector(name,ra,rb,a,q,z,h,m):  # annular sector solid
            f=lambda rad,t:(rad*math.cos(t),rad*math.sin(t))
            pts=[f(ra,a-q),f(ra,a),f(ra,a+q),f(rb,a+q),f(rb,a),f(rb,a-q),f(ra,a-q)]
            sg=[["NAME:PLSegment","SegmentType:=",t,"StartIndex:=",i,"NoOfPoints:=",k] for t,i,k in (("Arc",0,3),("Line",2,2),("Arc",3,3),("Line",5,2))]
            line(name,pts,sg,m,z)
            E.SweepAlongVector(["NAME:Selections","Selections:=",name,"NewPartsModelFlag:=","Model"],["NAME:VectorSweepParameters","DraftAngle:=","0deg","DraftType:=","Round","CheckFaceFaceIntersection:=",False,"SweepVectorX:=","0mm","SweepVectorY:=","0mm","SweepVectorZ:=","%.9fmm"%h])
        cyl("yoke",R,0,y,nm+"_core"); cyl("yb",r,0,y,"vacuum"); cut("yoke","yb")
        teeth=[]
        for i in range(Q): sector("t%d"%i,cs["r0"],cs["r1"],2*PI*i/Q,PI/Q*c["tooth"]/100.0,y,hs,nm+"_core"); teeth.append("t%d"%i)
        cyl("ring",R,z3,c["wall"],nm+"_iron"); cyl("rb",r,z3,c["wall"],"vacuum"); cut("ring","rb")
        mags=[]
        for k in range(NP): sector("m%d"%k,r,R,2*PI*k/NP,.84*PI/NP,z2,c["magnet"],nm+("_S" if k%2 else "_N")); mags.append("m%d"%k)
        B=D.GetModule("BoundarySetup"); zc=y+.3; hc=hs-.6; coils=[]
        for i,co in enumerate(c["coils"]):
            if not co: continue
            a=2*PI*i/Q; k="k%d"%i
            sector(k,cs["r0"]-cs["ins"]-cs["pack"],cs["r1"]+cs["ins"]+cs["pack"],a,cs["oh"],zc,hc,"copper"); sector("h%d"%i,cs["r0"]-cs["ins"],cs["r1"]+cs["ins"],a,cs["ih"],zc,hc,"vacuum"); cut(k,"h%d"%i); coils.append(k)
            f=lambda rad,z:(rad*math.cos(a),rad*math.sin(a),z); u,v=cs["r1"]+cs["ins"],cs["r1"]+cs["ins"]+cs["pack"]
            line("s%d"%i,[f(u,zc),f(v,zc),f(v,zc+hc),f(u,zc+hc),f(u,zc)],[["NAME:PLSegment","SegmentType:=","Line","StartIndex:=",j,"NoOfPoints:=",2] for j in range(4)],"vacuum",0)
            # sheet normal = (radial x axial) = -theta at the outer end; counter-clockwise coil current there runs along +theta
            B.AssignCurrent(["NAME:I%d"%i,"Objects:=",["s%d"%i],"Current:=","%.9g*cos(be-(%ddeg))*1A"%(co["sign"]*c["turns"]*c["Ipk"],120*co["phase"]),"IsSolid:=",False,"Point out of terminal:=",True])
        X=1.8*R; E.CreateRegion(["NAME:RegionParameters"]+sum([["+%sPaddingType:="%ax,"Absolute Offset","+%sPadding:="%ax,"%gmm"%(.9*R),"-%sPaddingType:="%ax,"Absolute Offset","-%sPadding:="%ax,"%gmm"%(.9*R)] for ax in "XYZ"],[]),at("Region","vacuum",.9))
        D.GetModule("MaxwellParameterSetup").AssignTorque(["NAME:Tq","Is Virtual:=",True,"Coordinate System:=","Global","Axis:=","Z","Is Positive:=",True,"Objects:=",mags+["ring"]])
        D.GetModule("MeshSetup").AssignLengthOp(["NAME:lm","RefineInside:=",True,"Enabled:=",True,"Objects:=",mags+teeth,"RestrictElem:=",False,"NumMaxElem:=","1000","RestrictLength:=",True,"MaxLength:=","1.5mm" if fine else "3mm"])
        D.GetModule("AnalysisSetup").InsertSetup("Magnetostatic",["NAME:S1","Enabled:=",True,"MaximumPasses:=",10,"MinimumPasses:=",3,"MinimumConvergedPasses:=",2,"PercentRefinement:=",30,"SolveFieldOnly:=",False,"PercentError:=",0.25 if fine else 0.5,"SolveMatrixAtLast:=",True,"UseIterativeSolver:=",False,"RelativeResidual:=",1e-06,"NonLinearResidual:=",0.001])
        P.Save(); say("built "+c["name"])
        D.GetModule("Optimetrics").InsertSetup("OptiParametric",["NAME:P1","IsEnabled:=",True,["NAME:ProdOptiSetupDataV2","SaveFields:=",False,"CopyMesh:=",True,"SolveWithCopiedMeshOnly:=",True],["NAME:StartingPoint"],"Sim. Setups:=",["S1"],
            ["NAME:Sweeps",["NAME:SweepDefinition","Variable:=","be","Data:=","%gdeg %gdeg"%(c["angle"],c["angle"]+180),"OffsetF1:=",False,"Synchronize:=",0]],["NAME:Sweep Operations"],["NAME:Goals"]])
        D.GetModule("Optimetrics").SolveSetup("P1")
        tag=c["name"].replace(" ","_").replace("/","-")+("_fine" if fine else "")
        Rp=D.GetModule("ReportSetup"); Rp.CreateReport("T","Magnetostatic","Rectangular Plot","S1 : LastAdaptive",[],["be:=",["All"]],["X Component:=","be","Y Component:=",["Tq.Torque"]],[])
        Rp.ExportToFile("T",WORK+"/T_%s.csv"%tag)
        try: D.ExportConvergence("S1","be='%gdeg'"%c["angle"],WORK+"/conv_%s.txt"%tag)
        except Exception as x: say("no convergence file: "+str(x))
        P.Save(); say("done "+c["name"])
except Exception as x:
    import traceback; say("ERROR "+str(x)); say(traceback.format_exc())
    try: say(oDesktop.GetMessages("","",0))
    except Exception: pass
say("end"); log.close()
