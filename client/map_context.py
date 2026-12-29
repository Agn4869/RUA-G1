"""Read-only historical evidence. Never used to authorize motion or localize a live robot."""
import numpy as np

from client.map_products import occupancy


def describe(record,elapsed):
    i,_=record.indices(elapsed)
    if not i:
        raise ValueError("no pose")
    row=record.mapping[i-1]
    grid,meta,floor=occupancy(record.cloud)
    res=meta["resolution"]
    # Query a 4 m square centred at the recorded IMU. Outside the grid stays unknown.
    x,y=np.floor((row[1:3]-meta["origin"][:2])/res).astype(int)
    patch=np.full((40,40),205,np.uint8)
    h,w=grid.shape
    xx,yy=np.arange(x-20,x+20),np.arange(y-20,y+20)
    valid_x,valid_y=(xx>=0)&(xx<w),(yy>=0)&(yy<h)
    patch[np.ix_(valid_y,valid_x)]=grid[np.ix_(h-1-yy[valid_y],xx[valid_x])]
    # 0.5 m tiles, rows from +Y to -Y. Preserve mixed/unknown evidence.
    tiles=patch[::-1].reshape(8,5,8,5)
    tally=lambda v:(tiles==v).sum(axis=(1,3)).tolist()
    return dict(mode="historical_replay_only",live=False,aligned_to_simulation=False,
                frame="LIO map XYZ in meters",pose_kind="mapping IMU",
                pose_xyz_m=row[1:4].round(3).tolist(),pose_elapsed_s=round(float(row[0]-record.mapping[0,0]),2),
                duration_s=round(record.duration,2),lidar_points=len(record.cloud),
                rgbd_points_total=0 if record.visual is None else len(record.visual),
                floor_z_estimate_m=round(floor,3),map_scope="final cloud, not a live scan",
                local_grid=dict(extent_m=4,tile_m=.5,cell_m=res,orientation="rows +Y to -Y, columns -X to +X",
                                cells_per_tile=25,unknown_cells=tally(205),obstacle_candidate_cells=tally(0),
                                floor_only_cells=tally(254)))


def explain(transport,text,summary):
    prompt="""你是 G1 离线 SLAM 回放的只读讲解员。只根据给定的历史几何数据，用简明中文回答。
局部栅格以回放位姿附近为中心，行由地图正Y到负Y，列由负X到正X。每块25格，未知不代表空地，
仅地面观测也不证明可通行。不能推断机器人当前实机位置、真实前方、物体类别或安全路线。
这是最终地图配历史位姿，和仿真场景未对齐。禁止输出运动指令或宣称执行动作。"""
    schema=dict(type="object",properties={"answer":{"type":"string"}},required=["answer"],additionalProperties=False)
    answer=transport(prompt,dict(question=text,map=summary),schema)["answer"]
    if not isinstance(answer,str) or not answer.strip():
        raise ValueError("empty map reply")
    return answer[:700]
