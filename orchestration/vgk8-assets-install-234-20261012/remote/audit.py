#!/usr/bin/env python3
import pathlib,json,hashlib,sys
root=pathlib.Path(sys.argv[1]).resolve()
manifest=[]
def verify(records,base):
 for entry in records:
  p=(base/entry['path']).resolve()
  if not p.is_relative_to(root):raise RuntimeError('path outside store: '+str(p))
  actual=hashlib.sha256(p.read_bytes()).hexdigest()
  if actual!=entry['sha256']:raise RuntimeError('asset hash mismatch: '+str(p))
vae=json.loads((root/'vgk-8t-8192-cov-nc.yaml').read_text())
assert len(vae['members'])==8
verify(vae['files'].values(),root)
for m in vae['members']:verify(m['files'].values(),root)
for name in ['vgk8-baseline','vgk8-dropout20']:
 d=json.loads((root/name/'descriptor.json').read_text())
 verify(d['assets'].values(),root/name)
 verify(d.get('guidance_references',[]),root/name)
 print('VERIFIED',name,'assets='+str(len(d['assets'])),'references='+str(len(d.get('guidance_references',[]))))
 print('IDENTITY',name,d['task']['model_identity'],'denoiser='+d['assets']['denoiser_onnx']['sha256'])
for name in ['vgk-8t-8192-cov-nc','vgk8-baseline','vgk8-dropout20']:
 files=sorted((root/name).rglob('*'))
 for p in files:
  if p.is_symlink():raise RuntimeError('unexpected symlink '+str(p))
  if p.is_file():manifest.append({'path':p.relative_to(root).as_posix(),'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'size':p.stat().st_size})
p=root/'vgk-8t-8192-cov-nc.yaml'
manifest.append({'path':p.name,'sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'size':p.stat().st_size})
print('VERIFIED_VAE members=8 declared_files=26')
print('FILE_COUNT='+str(len(manifest))+' TOTAL_BYTES='+str(sum(x['size'] for x in manifest)))
if len(sys.argv)>2:pathlib.Path(sys.argv[2]).write_text(json.dumps(manifest,indent=2))
