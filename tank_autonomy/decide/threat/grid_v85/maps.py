"""Convert the two Tank Challenge release grids to [z,x] cell centers."""
from pathlib import Path
import zipfile
import numpy as np

BASE = Path(__file__).resolve().parent

def asc(z,name):
    with z.open('DSM_shortdist/dsm/'+name+'.asc') as f:
        header = dict(f.readline().decode().split() for _ in range(6))
        a = np.loadtxt(f)[::-1]
    assert a.shape == (int(header['nrows']),int(header['ncols']))
    a[a==float(header['NODATA_value'])] = np.nan
    return a,float(header['cellsize'])

def save(name,dem,surface,cell,coverage):
    if not np.isfinite(dem).all() or dem.shape!=surface.shape:
        raise ValueError('inconsistent terrain')
    surface = np.fmax(dem,surface)
    np.savez_compressed(BASE/(name+'.npz'),dem=dem,surface=surface,cell=cell,coverage=coverage)
    print(name,dem.shape,'coverage',coverage.mean())

def convert_longdist(folder):
    dem,surface,scanned = (np.load(folder/(key+'.npy'),allow_pickle=False)
                           for key in ('dem','dsm','scanned'))
    if any(a.shape != (600,600) for a in (dem,surface,scanned)):
        raise ValueError('Expected 600 x 600 Longdist arrays at 0.5 m')
    coverage = (scanned==1) & np.isfinite(surface)
    save('longdist',dem,np.where(coverage,surface,np.nan),0.5,coverage)

def convert_shortdist(archive):
    with zipfile.ZipFile(archive) as z:
        source,step = asc(z,'dem')
        surface,cell = asc(z,'dsm')
        scanned,_ = asc(z,'scanned')
        i = (np.arange(len(surface))+.5)*cell/step
        # DEM has nodes on the border, DSM has cell centers.
        k = np.arange(len(source))
        mid = np.array([np.interp(i,k,row) for row in source])
        ground = np.array([np.interp(i,k,col) for col in mid.T]).T
        save('shortdist',ground,surface,cell,scanned==1)

if __name__=='__main__':
    import argparse
    cli=argparse.ArgumentParser()
    cli.add_argument('--longdist-dir',type=Path,default=BASE/'data/dsm_05m_longdist')
    cli.add_argument('--shortdist-zip',type=Path)
    args=cli.parse_args()
    convert_longdist(args.longdist_dir)
    if args.shortdist_zip:
        convert_shortdist(args.shortdist_zip)
