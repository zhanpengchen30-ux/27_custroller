Attribute VB_Name = "DumpMassProps"
' ============================================================
'  把装配体里每个零件的质量 / 质心（装配体坐标系）导出成文本
'  用法：SolidWorks 打开装配体 -> 工具 > 宏 > 新建 -> 粘贴本文件内容 -> 运行(F5)
'        输出到 D:\DM-program\massprops.txt
' ============================================================
Option Explicit

Const OUT_PATH As String = "D:\DM-program\massprops.txt"

Sub main()

    Dim swApp     As SldWorks.SldWorks
    Dim swModel   As SldWorks.ModelDoc2
    Dim swExt     As SldWorks.ModelDocExtension
    Dim vComps    As Variant
    Dim swComp    As SldWorks.Component2
    Dim vProps    As Variant
    Dim i         As Long
    Dim n         As Long
    Dim fso       As Object
    Dim ts        As Object
    Dim sName     As String
    Dim dMass     As Double
    Dim cx        As Double, cy As Double, cz As Double

    Set swApp = Application.SldWorks
    Set swModel = swApp.ActiveDoc

    If swModel Is Nothing Then
        MsgBox "请先打开装配体"
        Exit Sub
    End If
    If swModel.GetType <> swDocASSEMBLY Then
        MsgBox "当前文档不是装配体"
        Exit Sub
    End If

    Set swExt = swModel.Extension
    vComps = swModel.GetComponents(False)
    If IsEmpty(vComps) Then
        MsgBox "装配体里没有零件"
        Exit Sub
    End If

    Set fso = CreateObject("Scripting.FileSystemObject")
    Set ts = fso.CreateTextFile(OUT_PATH, True)

    ts.WriteLine "# 装配体质量属性导出"
    ts.WriteLine "# 文档: " & swModel.GetPathName
    ts.WriteLine "# 单位: 质量 kg, 坐标 m (装配体坐标系)"
    ts.WriteLine "# name" & vbTab & "mass_kg" & vbTab & "com_x" & vbTab & "com_y" & vbTab & "com_z"

    n = 0
    For i = 0 To UBound(vComps)
        Set swComp = vComps(i)
        If Not swComp.IsSuppressed() Then

            ' 只选这一个零件，然后取选中项的质量属性 —— 这样坐标就在装配体坐标系里
            swModel.ClearSelection2 True
            If swComp.Select4(False, Nothing, False) Then

                vProps = swExt.GetMassProperties2(1, 1, True, Nothing)

                If Not IsEmpty(vProps) Then
                    dMass = vProps(0)
                    cx = vProps(1)
                    cy = vProps(2)
                    cz = vProps(3)

                    sName = swComp.Name2
                    ts.WriteLine sName & vbTab & _
                                 Format(dMass, "0.000000") & vbTab & _
                                 Format(cx, "0.000000") & vbTab & _
                                 Format(cy, "0.000000") & vbTab & _
                                 Format(cz, "0.000000")
                    n = n + 1
                End If
            End If
        End If
    Next i

    swModel.ClearSelection2 True
    ts.WriteLine "# 共 " & n & " 个零件"
    ts.Close

    MsgBox "已导出 " & n & " 个零件到：" & vbCrLf & OUT_PATH & vbCrLf & vbCrLf & _
           "把这个文件发给我即可。"

End Sub
