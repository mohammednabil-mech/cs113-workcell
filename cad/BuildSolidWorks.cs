// Builds the workcell as native SOLIDWORKS parts and one assembly with the CS-113 arm.
// Run it with "Build SolidWorks files.bat". Sizes and positions come from solidworks_data.txt (written by make_cad.py).
// "Build SolidWorks camera files.bat" uses solidworks_camera_data.txt: it makes the camera and its stand, and a second
// assembly with them. That one only reads the other parts and does not touch the workcell assembly.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public static class BuildSolidWorks
{
    static ISldWorks app;
    static string folder;

    public static void Run(string dataFile, string outputFolder, string assemblyName)
    {
        folder = outputFolder;
        app = (ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application", true));
        app.Visible = true;
        Console.WriteLine("SOLIDWORKS " + app.RevisionNumber());

        int askValue = (int)swUserPreferenceToggle_e.swInputDimValOnCreate;
        bool asked = app.GetUserPreferenceToggle(askValue);
        app.SetUserPreferenceToggle(askValue, false);            // no pop-up for every dimension
        try
        {
            string[] lines = File.ReadAllLines(dataFile);
            List<string[]> places = new List<string[]>();
            for (int i = 0; i < lines.Length; i++)
            {
                string[] w = lines[i].Split(' ');
                if (w[0] == "place") places.Add(w);
                if (w[0] != "part") continue;
                List<string[]> features = new List<string[]>();
                for (int k = i + 1; k < lines.Length && !lines[k].StartsWith("part ") && !lines[k].StartsWith("place "); k++)
                    features.Add(lines[k].Split(' '));
                Part(w, features);
            }
            Assembly(places, assemblyName);
        }
        finally { app.SetUserPreferenceToggle(askValue, asked); }
    }

    static double N(string s) { return double.Parse(s, CultureInfo.InvariantCulture); }

    static IModelDoc2 New(swUserPreferenceStringValue_e template)
    {
        IModelDoc2 doc = (IModelDoc2)app.NewDocument(app.GetUserPreferenceStringValue((int)template), 0, 0, 0);
        if (doc == null)
            throw new Exception("SOLIDWORKS has no default template. Set it in Tools > Options > Default Templates.");
        return doc;
    }

    static void Save(IModelDoc2 doc, string path)
    {
        int errors = 0, warnings = 0;
        doc.ForceRebuild3(false);
        doc.ShowNamedView2("", (int)swStandardViews_e.swIsometricView);
        doc.ViewZoomtofit2();
        bool ok = doc.Extension.SaveAs(path, (int)swSaveAsVersion_e.swSaveAsCurrentVersion,
            (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref errors, ref warnings);
        if (!ok) throw new Exception("Could not save " + path + " (error " + errors + ")");
    }

    // Front, Top and Right plane, in this order in every language
    static IFeature Plane(IModelDoc2 doc, int index)
    {
        for (IFeature f = (IFeature)doc.FirstFeature(); f != null; f = (IFeature)f.GetNextFeature())
            if (f.GetTypeName2() == "RefPlane" && index-- == 0) return f;
        throw new Exception("Reference plane not found");
    }

    static void Sketch(IModelDoc2 doc, int plane, double smallest)
    {
        doc.ClearSelection2(true);
        Plane(doc, plane).Select2(false, 0);
        doc.SketchManager.InsertSketch(true);
        doc.ViewZoomTo2(-2 * smallest, -2 * smallest, 0, 2 * smallest, 2 * smallest, 0);   // SOLIDWORKS drops shapes that look too thin on the screen
        doc.SketchManager.AddToDB = true;                        // exact points, no snapping
    }

    static bool Define(IModelDoc2 doc)
    {
        doc.SketchManager.AddToDB = false;
        doc.ClearSelection2(true);
        doc.Extension.SelectByID2("Point1@Origin", "EXTSKETCHPOINT", 0, 0, 0, false, 6, null, 0);   // 6 = both datums
        doc.SketchManager.FullyDefineSketch(true, true, 1023 /* all relation types */, true,
            (int)swAutodimScheme_e.swAutodimSchemeBaseline, null, (int)swAutodimScheme_e.swAutodimSchemeBaseline, null,
            (int)swAutodimHorizontalPlacement_e.swAutodimHorizontalPlacementBelow,
            (int)swAutodimVerticalPlacement_e.swAutodimVerticalPlacementLeft);
        return ((ISketch)doc.SketchManager.ActiveSketch).GetConstrainedStatus() == (int)swConstrainedStatus_e.swFullyConstrained;
    }

    static IFeature Extrude(IModelDoc2 doc, double height, double start)      // start: height above the sketch
    {
        int blind = (int)swEndConditions_e.swEndCondBlind;
        return (IFeature)doc.FeatureManager.FeatureExtrusion3(true, false, height < 0, blind, blind, Math.Abs(height), 0,
            false, false, false, false, 0, 0, false, false, false, false, true, true, true,
            (int)(start == 0 ? swStartConditions_e.swStartSketchPlane : swStartConditions_e.swStartOffset), start, false);
    }

    static void Part(string[] head, List<string[]> features)
    {
        IModelDoc2 doc = New(swUserPreferenceStringValue_e.swDefaultTemplatePart);
        doc.Extension.SetUserPreferenceInteger((int)swUserPreferenceIntegerValue_e.swUnitSystem, 0, (int)swUnitSystem_e.swUnitSystem_MMGS);
        ISketchManager sketch = doc.SketchManager;
        int open = 0;
        foreach (string[] f in features)
        {
            IFeature made;
            if (f[0] == "rect")
            {
                double x = N(f[2]), y = N(f[3]), sx = N(f[4]) / 2, sy = N(f[5]) / 2;
                Sketch(doc, 1, 2 * Math.Min(sx, sy));
                sketch.CreateCornerRectangle(x - sx, y - sy, 0, x + sx, y + sy, 0);
                if (!Define(doc)) open++;
                made = Extrude(doc, N(f[6]), f.Length > 7 ? N(f[7]) : 0);
            }
            else if (f[0] == "circle")
            {
                Sketch(doc, 1, N(f[2]));
                sketch.CreateCircleByRadius(0, 0, 0, N(f[2]) / 2);
                if (!Define(doc)) open++;
                made = Extrude(doc, N(f[3]), 0);
            }
            else
            {
                double r = N(f[2]) / 2;                          // half disc on the Front plane, turned round the Y axis
                Sketch(doc, 0, r);
                ISketchSegment axis = (ISketchSegment)sketch.CreateLine(0, 0, 0, 0, 2 * r, 0);
                sketch.CreateArc(0, r, 0, 0, 0, 0, 0, 2 * r, 0, 1);
                if (!Define(doc)) open++;
                doc.ClearSelection2(true);
                ISelectData mark = (ISelectData)((ISelectionMgr)doc.SelectionManager).CreateSelectData();
                mark.Mark = 16;                                  // 16 = axis of revolution
                axis.Select4(false, (SelectData)mark);
                made = (IFeature)doc.FeatureManager.FeatureRevolve2(true, true, false, false, false, false,
                    (int)swEndConditions_e.swEndCondBlind, 0, 2 * Math.PI, 0, false, false, 0, 0, 0, 0, 0, true, true, true);
            }
            if (made == null) throw new Exception(head[1] + ": feature " + f[1] + " was not created");
            made.Name = f[1];
        }
        doc.MaterialPropertyValues = new double[] { N(head[2]), N(head[3]), N(head[4]), 0.6, 1, 0.3, 0.3, 0, 0 };
        string path = Path.Combine(folder, head[1] + ".SLDPRT");
        Save(doc, path);
        object[] bodies = (object[])((IPartDoc)doc).GetBodies2((int)swBodyType_e.swSolidBody, false);
        IMassProperty mass = (IMassProperty)doc.Extension.CreateMassProperty();
        double[] box = (double[])((IPartDoc)doc).GetPartBox(true);
        Console.WriteLine("{0,-28} {1} body, {2:F2} cm3, height {3:F1} to {4:F1} mm{5}", head[1], bodies == null ? 0 : bodies.Length,
            mass.Volume * 1e6, box[1] * 1000, box[4] * 1000, open == 0 ? "" : ", " + open + " sketch(es) not fully defined");
    }

    static void Assembly(List<string[]> places, string name)
    {
        IModelDoc2 doc = New(swUserPreferenceStringValue_e.swDefaultTemplateAssembly);
        string title = doc.GetTitle();
        IAssemblyDoc assembly = (IAssemblyDoc)doc;
        IMathUtility math = (IMathUtility)app.GetMathUtility();
        List<string> opened = new List<string>();
        int errors = 0, warnings = 0;
        foreach (string[] w in places)
        {
            string path = Path.Combine(folder, w[1] + ".SLDPRT");
            if (!opened.Contains(path))
            {
                if (app.GetOpenDocumentByName(path) == null)
                {
                    IModelDoc2 part = (IModelDoc2)app.OpenDoc6(path, (int)swDocumentTypes_e.swDocPART, (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref errors, ref warnings);
                    if (part == null) throw new Exception("Could not open " + path + " (error " + errors + ")");
                    if (errors != 0) Console.WriteLine("{0,-28} opened with SOLIDWORKS code {1}", w[1], errors);   // the servo gives 2 but opens
                }
                opened.Add(path);
                app.ActivateDoc3(title, false, (int)swRebuildOnActivation_e.swDontRebuildActiveDoc, ref errors);
            }
            IComponent2 c = (IComponent2)assembly.AddComponent5(path,
                (int)swAddComponentConfigOptions_e.swAddComponentConfigOptions_CurrentSelectedConfig, "", false, "", 0, 0, 0);
            if (c == null) throw new Exception("Could not add " + w[1]);
            double[] m = new double[16];
            for (int i = 0; i < 12; i++) m[i] = N(w[2 + i]);
            m[12] = 1;                                           // scale
            c.Select4(false, null, false);
            assembly.UnfixComponent();
            c.Transform2 = (MathTransform)math.CreateTransform(m);
            c.Select4(false, null, false);
            assembly.FixComponent();
        }
        doc.ClearSelection2(true);
        Save(doc, Path.Combine(folder, name + ".SLDASM"));
        double worst = 0;                                        // every component must sit where the simulation has it
        object[] components = (object[])assembly.GetComponents(true);
        for (int i = 0; i < components.Length; i++)
        {
            double[] got = (double[])((IComponent2)components[i]).Transform2.ArrayData;
            double nearest = double.MaxValue;
            foreach (string[] w in places)
            {
                if (!((IComponent2)components[i]).Name2.StartsWith(w[1] + "-")) continue;
                double off = 0;
                for (int k = 0; k < 12; k++) off = Math.Max(off, Math.Abs(got[k] - N(w[2 + k])));
                nearest = Math.Min(nearest, off);
            }
            worst = Math.Max(worst, nearest);
        }
        Console.WriteLine("{0,-28} {1} components, largest position error {2:F4} mm", name, components.Length, worst * 1000);
        foreach (string path in opened) app.CloseDoc(Path.GetFileName(path));
    }
}
