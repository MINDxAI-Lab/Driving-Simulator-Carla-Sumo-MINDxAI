from pathlib import Path
import zipfile,json,hashlib
from collections import Counter
root=Path(__file__).resolve().parents[2]
target=root/'Build/Combined_Scene_Runtime/WindowsNoEditor'
base='CarlaUE4/Content/Combined_Scene/Maps/Combined_Scene/'
archive=max((root/'Build/UE4Carla').glob('Combined_Scene_*.zip'),key=lambda p:p.stat().st_mtime)
def digest(data):return hashlib.sha256(data).hexdigest()
with zipfile.ZipFile(archive) as z:
    names=z.namelist()
    assert base+'Combined_Scene.umap' in names
    assert base+'Combined_Scene.uexp' in names
    assert [n for n in names if n.startswith('CarlaUE4/Content/Combined_Scene/Maps/') and n.endswith('.umap')]==[base+'Combined_Scene.umap']
    cfg=json.loads(z.read('CarlaUE4/Content/Carla/Config/Combined_Scene.Package.json'))
    assert len(cfg['maps'])==1 and cfg['maps'][0]['name']=='Combined_Scene'
    xodr=base+'OpenDrive/Combined_Scene.xodr'
    assert digest(z.read(xodr))==digest((root/'Combined_Scene/Combined_Scene.xodr').read_bytes())
    for name in [base+'Nav/Combined_Scene.bin',base+'TM/Combined_Scene.bin']:
        assert z.getinfo(name).file_size>40,name
    for info in z.infolist():
        if info.filename.startswith('CarlaUE4/'):
            dest=(target/info.filename).resolve()
            assert target.resolve() in dest.parents
            z.extract(info,target)
    print('VERIFIED_ZIP',archive.name,archive.stat().st_size, 'UMAP',z.getinfo(base+'Combined_Scene.umap').file_size,'MAP_ASSETS',sum(n.startswith('CarlaUE4/Content/Combined_Scene/') and n.endswith('.uasset') for n in names))

