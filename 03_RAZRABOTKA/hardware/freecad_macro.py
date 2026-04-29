import FreeCAD, Part, os
doc = FreeCAD.newDocument("MAZUT-CAT_Assembly_v2")
COLORS = {"hull":(0.8,0.9,1.0), "skim":(0.6,0.6,0.6), "elec":(0.2,0.2,0.2), "sensor":(0.9,0.6,0.1)}

def box(name, p, s, c=COLORS["hull"]):
    b=Part.makeBox(s[0],s[1],s[2]); b.translate(p)
    o=doc.addObject("Part::Feature",name); o.Shape=b; o.ViewObject.ShapeColor=c; return o

box("Hull_L",(0,0,0),(2600,500,600))
box("Hull_R",(0,1310,0),(2600,500,600))
box("Beam_F",(400,450,450),(1310,400,100))
box("Beam_R",(2200,450,450),(1310,400,100))

drum=Part.makeCylinder(200,300,(1055,500,250)); o=doc.addObject("Part::Feature","Drum"); o.Shape=drum; o.ViewObject.ShapeColor=COLORS["skim"]
trough=Part.makeBox(380,160,110,(900,500,350)); o=doc.addObject("Part::Feature","Trough"); o.Shape=trough; o.ViewObject.ShapeColor=COLORS["skim"]

box("Elec_Box",(1000,700,400),(400,300,200),COLORS["elec"])
box("Sensor_UV",(950,600,380),(80,40,60),COLORS["sensor"])
box("Sensor_Cap",(950,550,380),(80,40,60),COLORS["sensor"])

doc.recompute(); FreeCAD.Gui.SendMsgToActiveView("ViewFit")
out=os.path.expanduser("~/MAZUT-CAT_v2.step"); Part.export(doc.Objects, out)
print(f"✅ Экспорт: {out}")