"""Dung hinh 3D bang VTK (offscreen) cho sach huong dan lap."""
import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
from PIL import Image

UPW = np.array([0.0, -1.0, 0.0])


def polydata(T):
    T = np.asarray(T, float)
    n = len(T)
    pts = vtk.vtkPoints()
    pts.SetData(numpy_to_vtk(T.reshape(-1, 3).copy(), deep=True))
    cells = np.hstack([np.full((n, 1), 3), np.arange(3 * n).reshape(n, 3)]).astype(np.int64).ravel()
    ca = vtk.vtkCellArray()
    ca.SetCells(n, numpy_to_vtkIdTypeArray(cells, deep=True))
    pd = vtk.vtkPolyData()
    pd.SetPoints(pts)
    pd.SetPolys(ca)
    cl = vtk.vtkCleanPolyData()
    cl.SetInputData(pd)
    cl.SetTolerance(1e-6)
    nm = vtk.vtkPolyDataNormals()
    nm.SetInputConnection(cl.GetOutputPort())
    nm.SetFeatureAngle(35)
    nm.SplittingOn()
    nm.Update()
    surf = vtk.vtkPolyData()
    surf.DeepCopy(nm.GetOutput())
    fe = vtk.vtkFeatureEdges()
    fe.SetInputConnection(cl.GetOutputPort())
    fe.BoundaryEdgesOn()
    fe.FeatureEdgesOn()
    fe.SetFeatureAngle(40)
    fe.ManifoldEdgesOff()
    fe.NonManifoldEdgesOff()
    fe.Update()
    edges = vtk.vtkPolyData()
    edges.DeepCopy(fe.GetOutput())
    return surf, edges


class Scene:
    def __init__(self, parts, size=(1200, 900)):
        self.parts = parts                     # ten -> dict(t, col, kind)
        self.cache = {}
        self.size = size
        self.ren = vtk.vtkRenderer()
        self.ren.SetBackground(1, 1, 1)
        self.win = vtk.vtkRenderWindow()
        self.win.SetOffScreenRendering(1)
        self.win.AddRenderer(self.ren)
        self.win.SetSize(*size)
        self.win.SetMultiSamples(8)
        self.ren.RemoveAllLights()
        kit = vtk.vtkLightKit()
        kit.SetKeyLightIntensity(0.95)
        kit.AddLightsToRenderer(self.ren)
        self.ren.SetAmbient(0.25, 0.25, 0.25)
        self.win.SetAlphaBitPlanes(1)
        self.ren.SetUseDepthPeeling(1)
        self.ren.SetMaximumNumberOfPeels(8)

    def pd(self, name):
        if name not in self.cache:
            self.cache[name] = polydata(self.parts[name]["t"])
        return self.cache[name]

    def _actor(self, pd, col, offset, alpha=1.0, edge=False, lw=1.2):
        m = vtk.vtkPolyDataMapper()
        m.SetInputData(pd)
        m.ScalarVisibilityOff()
        if edge:
            m.SetResolveCoincidentTopologyToPolygonOffset()
        a = vtk.vtkActor()
        a.SetMapper(m)
        off = np.asarray(offset, float)
        if off.shape == (4, 4):                      # bien doi day du (quay + tinh tien)
            M = vtk.vtkMatrix4x4()
            for r in range(4):
                for c in range(4):
                    M.SetElement(r, c, float(off[r, c]))
            a.SetUserMatrix(M)
        else:
            a.SetPosition(*[float(v) for v in off])
        p = a.GetProperty()
        p.SetColor(*col)
        p.SetOpacity(alpha)
        if edge:
            p.SetLineWidth(lw)
            p.LightingOff()
        else:
            p.SetAmbient(0.18)
            p.SetDiffuse(0.85)
            p.SetSpecular(0.25)
            p.SetSpecularPower(25)
            p.SetInterpolationToPhong()
        self.ren.AddActor(a)
        return a

    def render(self, items, view, focus_pts, margin=1.12, arrows=(), size=None, pad_px=0):
        """items: list (ten, offset(3), mode) voi mode 'old' | 'new'.
        view: vector huong tu tam nhin ra camera (he the gioi). focus_pts: diem (N,3) can nam trong khung."""
        self.ren.RemoveAllViewProps()
        if size:
            self.win.SetSize(*size)
        for name, off, mode in items:
            surf, edges = self.pd(name)
            c = np.array(self.parts[name]["col"], float)
            if mode == "old":
                c = c * 0.55 + 0.45 * np.array([0.93, 0.93, 0.93])
            if mode == "ghost":
                self._actor(surf, c * 0.6 + 0.4, off, alpha=0.18)
                self._actor(edges, (0.55, 0.55, 0.6), off, alpha=0.5, edge=True, lw=0.8)
                continue
            self._actor(surf, c, off)
            ec = (0.15, 0.15, 0.15) if mode == "new" else (0.45, 0.45, 0.45)
            if self.parts[name]["kind"] == "screw":
                ec = (0.25, 0.25, 0.28)
            self._actor(edges, ec, off, edge=True, lw=1.4 if mode == "new" else 0.8)
        for p0, p1 in arrows:
            self._arrow(np.asarray(p0, float), np.asarray(p1, float))
        cam = self.ren.GetActiveCamera()
        cam.ParallelProjectionOn()
        v = np.asarray(view, float)
        v /= np.linalg.norm(v)
        up = UPW - (UPW @ v) * v
        if np.linalg.norm(up) < 1e-3:
            up = np.array([0, 0, 1.0])
        up /= np.linalg.norm(up)
        right = np.cross(up, v)          # truc ngang man hinh
        P = np.asarray(focus_pts, float).reshape(-1, 3)
        xs, ys = P @ right, P @ up
        w, h = self.win.GetSize()
        cxs, cys = (xs.min() + xs.max()) / 2, (ys.min() + ys.max()) / 2
        half_h = max((ys.max() - ys.min()) / 2, (xs.max() - xs.min()) / 2 * h / w) * margin
        half_h = max(half_h, 6.0)
        depth = P @ v
        center = cxs * right + cys * up + ((depth.min() + depth.max()) / 2) * v
        cam.SetFocalPoint(*center)
        cam.SetPosition(*(center + v * 2000))
        cam.SetViewUp(*up)
        cam.SetParallelScale(half_h)
        cam.SetClippingRange(1, 5000)
        self.win.Render()
        f = vtk.vtkWindowToImageFilter()
        f.SetInput(self.win)
        f.ReadFrontBufferOff()
        f.Update()
        img = f.GetOutput()
        dims = img.GetDimensions()
        from vtk.util.numpy_support import vtk_to_numpy
        arr = vtk_to_numpy(img.GetPointData().GetScalars()).reshape(dims[1], dims[0], -1)[::-1, :, :3]
        return Image.fromarray(arr.copy())

    def _arrow(self, p0, p1):
        """Mui ten net dut tu p0 (vi tri thao roi) toi p1 (vi tri lap)."""
        d = p1 - p0
        L = np.linalg.norm(d)
        if L < 1:
            return
        u = d / L
        seg = 3.0
        pts = vtk.vtkPoints()
        lines = vtk.vtkCellArray()
        t = 0.0
        while t < L - 6:
            a, b = p0 + u * t, p0 + u * min(t + seg, L - 6)
            i = pts.InsertNextPoint(*a)
            pts.InsertNextPoint(*b)
            lines.InsertNextCell(2)
            lines.InsertCellPoint(i)
            lines.InsertCellPoint(i + 1)
            t += 2 * seg
        pd = vtk.vtkPolyData()
        pd.SetPoints(pts)
        pd.SetLines(lines)
        self._actor(pd, (0.85, 0.1, 0.1), (0, 0, 0), edge=True, lw=2.2)
        cone = vtk.vtkConeSource()
        cone.SetHeight(6)
        cone.SetRadius(2.2)
        cone.SetResolution(16)
        cone.SetDirection(*u)
        cone.SetCenter(*(p1 - u * 3))
        cone.Update()
        a = self._actor(cone.GetOutput(), (0.85, 0.1, 0.1), (0, 0, 0))
        a.GetProperty().LightingOff()
