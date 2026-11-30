"""Inspect the native depth-to-edge operations on saved real frames.

Single-frame observational reconstruction, not a full multi-frame map replay.
"""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np


def inspect(folder, label):
    metadata=json.loads((folder/f'{label}-depth.json').read_text())
    if metadata['encoding']!='32FC1' or metadata.get('is_bigendian',False):
        raise ValueError('Expected saved little-endian 32FC1')
    width,height=metadata['width'],metadata['height']
    depth=np.fromfile(folder/f'{label}-depth.bin',dtype='<f4').reshape(height,metadata['step']//4)[:,:width]
    inv=np.zeros_like(depth)
    valid=np.isfinite(depth)&(depth>=.1)&(depth<=100.)
    inv[valid]=1./depth[valid]
    small=cv2.resize(inv,(width//10,height//10),interpolation=cv2.INTER_LINEAR)
    gray=np.full(small.shape,255,np.uint8)
    valid=small>1.e-2
    raw=np.full(small.shape,np.nan,np.float32)
    raw[valid]=1./small[valid]
    gray[valid]=(raw[valid]/99.9*200).astype(np.uint8)
    inflated=cv2.erode(gray,np.ones((3,3),np.uint8))
    edges=cv2.Canny(inflated,.1,.3)>0
    quantized=inflated.astype(np.float32)*99.9/200.
    emitted=edges&(quantized>=.1)&(quantized<=100.)
    # Neighborhood range is an observation, not a safe/free-space classifier.
    lo=cv2.erode(np.nan_to_num(raw,nan=100),np.ones((3,3),np.uint8))
    hi=cv2.dilate(np.nan_to_num(raw,nan=100),np.ones((3,3),np.uint8))
    span=hi-lo
    report={
        'run':folder.name,'label':label,'source_stamp':metadata['stamp'],
        'reconstruction':'native inverse-depth bilinear resize / uint8 quantization / 3x3 erosion / Canny',
        'downsampled_shape':list(small.shape),'canny_pixels':int(edges.sum()),
        'emitted_edge_pixels':int(emitted.sum()),
        'emitted_with_local_depth_span_below_0_1m':int((emitted&(span<.1)).sum()),
        'emitted_with_local_depth_span_at_least_1m':int((emitted&(span>=1)).sum()),
        'quantization_step_m':99.9/200.,
        'limitation':'Local span is a diagnostic only. No seed clearance, physical traversability, historical map state or root cause is proven.',
    }
    return report,raw,emitted,span


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--label',default='navigation-start')
    args=parser.parse_args()
    report,raw,edges,span=inspect(args.folder,args.label)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,2,figsize=(10,4))
    image=axes[0].imshow(raw,cmap='viridis',vmin=0,vmax=20)
    fig.colorbar(image,ax=axes[0],label='Depth (m)')
    axes[0].set_title('Saved real depth / downsampled inverse depth')
    axes[1].imshow(raw,cmap='gray',vmin=0,vmax=20)
    y,x=np.where(edges&(span<.1));axes[1].scatter(x,y,s=12,c='orange',label='Edge: local range <0.1 m')
    y,x=np.where(edges&(span>=.1));axes[1].scatter(x,y,s=12,c='red',label='Other emitted edge')
    axes[1].legend(fontsize=7);axes[1].set_title('Reconstructed emitted edge pixels')
    fig.tight_layout()
    destination=args.folder/(args.label+'-edge-review')
    fig.savefig(destination.with_suffix('.png'),dpi=150)
    destination.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
