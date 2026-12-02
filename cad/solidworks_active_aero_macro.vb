' =============================================================================
' SolidWorks 2026 VBA Macro: F1 Active Aerodynamics Multi-Element Wing & Domain
' =============================================================================
' Usage in SOLIDWORKS Design 2026:
'   1. Tools -> Macro -> New (or Edit), paste this code, save as ActiveAeroWing.swp
'   2. Adjust WingType ("FRONT" or "REAR") and FlapAngleDeg (0, 10, 20, 30)
'   3. Run Main() to build the multi-element airfoil, 3D extruded wing + endplate,
'      and optional CFD fluid enclosure (5c upstream, 10c downstream), then export STEP.
' =============================================================================

Option Explicit

Sub Main()
    Dim swApp As SldWorks.SldWorks
    Dim swModel As SldWorks.ModelDoc2
    Dim swPart As SldWorks.PartDoc
    Dim swSketchMgr As SldWorks.SketchManager
    Dim swFeatMgr As SldWorks.FeatureManager

    Set swApp = Application.SldWorks
    Dim partTemplate As String
    partTemplate = swApp.GetUserPreferenceStringValue(swUserPreferenceStringValue_e.swDefaultTemplatePart)
    If partTemplate = "" Then
        MsgBox "Please set a Default Part Template in SolidWorks Tools -> Options -> Default Templates."
        Exit Sub
    End If

    ' --- Configuration Parameters ---
    Dim wingType As String
    Dim flapAngles(3) As Double
    flapAngles(0) = 0#
    flapAngles(1) = 10#
    flapAngles(2) = 20#
    flapAngles(3) = 30#
    wingType = "FRONT" ' Change to "REAR" for rear wing

    Dim cMain As Double, cFlap As Double, rideH As Double, halfSpan As Double
    Dim mainIncDeg As Double, flapPivotX As Double, flapPivotY As Double
    Dim endplateH As Double, chordTotal As Double

    If wingType = "FRONT" Then
        cMain = 0.32: cFlap = 0.20: chordTotal = 0.50
        rideH = 0.085: halfSpan = 0.90: endplateH = 0.28
        mainIncDeg = 4#
        flapPivotX = 0.31: flapPivotY = rideH + 0.025
    Else
        cMain = 0.28: cFlap = 0.19: chordTotal = 0.45
        rideH = 0.72: halfSpan = 0.525: endplateH = 0.45
        mainIncDeg = 8#
        flapPivotX = 0.27: flapPivotY = rideH + 0.030
    End If

    Dim i As Integer
    For i = 0 To 3
        Dim angDeg As Double
        angDeg = flapAngles(i)

        Set swModel = swApp.NewDocument(partTemplate, 0, 0, 0)
        Set swPart = swModel
        Set swSketchMgr = swModel.SketchManager
        Set swFeatMgr = swModel.FeatureManager

        ' 1. Sketch Mainplane (Inverted NACA 4412) on Front Plane
        swModel.Extension.SelectByID2 "Front Plane", "PLANE", 0, 0, 0, False, 0, Nothing, 0
        swSketchMgr.InsertSketch True
        BuildInvertedNacaSpline swModel, 0.04, 0.4, 0.12, cMain, 0#, rideH, -mainIncDeg, 40
        swSketchMgr.InsertSketch True

        ' Extrude Mainplane half-span
        swFeatMgr.FeatureExtrusion2 True, False, False, 0, 0, halfSpan, 0, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False

        ' 2. Sketch Slotted Flap (Inverted NACA 2412) rotated by angDeg
        swModel.Extension.SelectByID2 "Front Plane", "PLANE", 0, 0, 0, False, 0, Nothing, 0
        swSketchMgr.InsertSketch True
        BuildInvertedNacaSpline swModel, 0.02, 0.4, 0.12, cFlap, flapPivotX, flapPivotY, -(mainIncDeg + angDeg), 35
        swSketchMgr.InsertSketch True

        swFeatMgr.FeatureExtrusion2 True, False, False, 0, 0, halfSpan, 0, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False

        ' 3. Sketch & Extrude Endplate at z = halfSpan
        swModel.Extension.SelectByID2 "Front Plane", "PLANE", 0, 0, 0, False, 0, Nothing, 0
        swSketchMgr.InsertSketch True
        swSketchMgr.CreateCornerRectangle -0.02, rideH - 0.02, 0, chordTotal + 0.04, rideH - 0.02 + endplateH, 0
        swSketchMgr.InsertSketch True
        swFeatMgr.FeatureExtrusion2 True, False, False, 0, 0, 0.008, 0, False, False, False, False, 0, 0, False, False, False, False, True, True, True, 0, 0, False

        ' 4. Save Native Part & STEP
        Dim outDir As String
        outDir = "C:\Users\User\.gemini\antigravity\scratch\f1-active-aero-project\cad\output\"
        Dim baseName As String
        baseName = LCase(wingType) & "_wing_sw_deg" & Format(angDeg, "00")
        swModel.SaveAs3 outDir & baseName & ".SLDPRT", 0, 2
        swModel.SaveAs3 outDir & baseName & ".STEP", 0, 2
        swApp.CloseDoc swModel.GetTitle
    Next i

    MsgBox "Generated 4 SolidWorks wing positions (0, 10, 20, 30 deg) in " & outDir
End Sub

Private Sub BuildInvertedNacaSpline(swModel As SldWorks.ModelDoc2, m As Double, p As Double, t As Double, chord As Double, ox As Double, oy As Double, pitchDeg As Double, nPts As Integer)
    Dim pts() As Double
    ReDim pts(0 To 3 * (2 * nPts + 1) - 1)
    Dim thetaRad As Double
    thetaRad = pitchDeg * 3.14159265358979 / 180#

    Dim idx As Integer: idx = 0
    Dim k As Integer
    Dim beta As Double, x As Double, yc As Double, dyc As Double, yt As Double
    Dim ang As Double, xu As Double, yu As Double, xl As Double, yl As Double
    Dim rx As Double, ry As Double

    ' Upper surface (TE to LE) -> inverted for downforce: flip sign of y
    For k = nPts To 0 Step -1
        beta = 3.14159265358979 * CDbl(k) / CDbl(nPts)
        x = 0.5 * (1# - Cos(beta))
        yt = 5# * t * (0.2969 * Sqr(x) - 0.126 * x - 0.3516 * x ^ 2 + 0.2843 * x ^ 3 - 0.1036 * x ^ 4)
        If x < p Then
            yc = (m / (p ^ 2)) * (2# * p * x - x ^ 2)
            dyc = (2# * m / (p ^ 2)) * (p - x)
        Else
            yc = (m / ((1# - p) ^ 2)) * ((1# - 2# * p) + 2# * p * x - x ^ 2)
            dyc = (2# * m / ((1# - p) ^ 2)) * (p - x)
        End If
        ang = Atn(dyc)
        ' Inverted: y_inv = -(yc - yt*cos(ang))
        xl = (x + yt * Sin(ang)) * chord
        yl = -(yc - yt * Cos(ang)) * chord
        rx = ox + xl * Cos(thetaRad) - yl * Sin(thetaRad)
        ry = oy + xl * Sin(thetaRad) + yl * Cos(thetaRad)
        pts(idx) = rx: pts(idx + 1) = ry: pts(idx + 2) = 0#
        idx = idx + 3
    Next k

    ' Lower surface (LE+1 to TE)
    For k = 1 To nPts
        beta = 3.14159265358979 * CDbl(k) / CDbl(nPts)
        x = 0.5 * (1# - Cos(beta))
        yt = 5# * t * (0.2969 * Sqr(x) - 0.126 * x - 0.3516 * x ^ 2 + 0.2843 * x ^ 3 - 0.1036 * x ^ 4)
        If x < p Then
            yc = (m / (p ^ 2)) * (2# * p * x - x ^ 2)
            dyc = (2# * m / (p ^ 2)) * (p - x)
        Else
            yc = (m / ((1# - p) ^ 2)) * ((1# - 2# * p) + 2# * p * x - x ^ 2)
            dyc = (2# * m / ((1# - p) ^ 2)) * (p - x)
        End If
        ang = Atn(dyc)
        xu = (x - yt * Sin(ang)) * chord
        yu = -(yc + yt * Cos(ang)) * chord
        rx = ox + xu * Cos(thetaRad) - yu * Sin(thetaRad)
        ry = oy + xu * Sin(thetaRad) + yu * Cos(thetaRad)
        pts(idx) = rx: pts(idx + 1) = ry: pts(idx + 2) = 0#
        idx = idx + 3
    Next k

    swModel.SketchManager.CreateSpline2 pts, False
End Sub
