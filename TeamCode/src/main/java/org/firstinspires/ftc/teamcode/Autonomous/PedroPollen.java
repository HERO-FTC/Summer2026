package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.*;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.openftc.easyopencv.*;
import org.opencv.core.*;
import org.opencv.imgproc.Imgproc;
import org.opencv.ml.RTrees;
import java.io.*;
import java.util.ArrayList;

@TeleOp(name="BioBuzz | Pedro Go To Pollen",group="Vision")
public class PedroPollen extends LinearOpMode {

    private static final boolean ENABLE_DRIVE=false;
    private static final int STOP_WIDTH=110;
    private volatile boolean closing;
    private volatile int error;
    private static class Target {
        final long time;
        final int x,width,streak;
        Target(long t,int x,int w,int n){time=t;this.x=x;width=w;streak=n;}
    }
    private static class Pipeline extends OpenCvPipeline {
        volatile Target last=new Target(0,0,0,0);
        final RTrees forest;
        Pipeline(String path){
            forest=RTrees.load(path);
            if(forest.empty() || forest.getVarCount()!=30) throw new IllegalStateException("Invalid field.xml");
        }
        boolean accepts(Mat rgb, Rect r){
            Mat crop=rgb.submat(r), small=new Mat(), gray=new Mat(),blur=new Mat(),delta=new Mat(),edges=new Mat();
            Mat sample=new Mat(1,30,CvType.CV_32F),votes=new Mat();
            MatOfDouble mean=new MatOfDouble(),sd=new MatOfDouble();
            try {
                Imgproc.resize(crop,small,new Size(24,24),0,0,Imgproc.INTER_AREA);
                Imgproc.cvtColor(small,gray,Imgproc.COLOR_RGB2GRAY);
                Imgproc.GaussianBlur(gray,blur,new Size(7,7),0);
                Core.absdiff(gray,blur,delta);
                Imgproc.Canny(gray,edges,32,80);
                float[] f=new float[30]; int i=0;
                for(Mat m:new Mat[]{gray,delta,edges}){
                    for(Rect region:new Rect[]{new Rect(3,3,18,18),new Rect(0,0,24,6),
                            new Rect(0,18,24,6),new Rect(0,0,6,24),new Rect(18,0,6,24)}){
                        Mat sub=m.submat(region);
                        Core.meanStdDev(sub,mean,sd);
                        sub.release();
                        f[i++]=(float)mean.get(0,0)[0]; f[i++]=(float)sd.get(0,0)[0];
                    }
                }
                sample.put(0,0,f);
                forest.getVotes(sample,votes,0);
                double yes=votes.get(1,1)[0];
                return yes>=.85*(yes+votes.get(1,0)[0]);
            } finally {
                for(Mat m:new Mat[]{crop,small,gray,blur,delta,edges,sample,votes,mean,sd}) m.release();
            }
        }
        @Override public Mat processFrame(Mat input){
            long now=System.nanoTime();
            Mat hsv=new Mat(),mask=new Mat(),hier=new Mat();
            ArrayList<MatOfPoint> contours=new ArrayList<>();
            Rect best=null;
            try {
                Imgproc.cvtColor(input,hsv,Imgproc.COLOR_RGB2HSV);
                Core.inRange(hsv,new Scalar(12,65,60),new Scalar(43,255,255),mask);
                Imgproc.findContours(mask,contours,hier,Imgproc.RETR_EXTERNAL,Imgproc.CHAIN_APPROX_SIMPLE);
                for(MatOfPoint c:contours){
                    Rect r=Imgproc.boundingRect(c);
                    double ratio=(double)r.width/r.height,fill=Imgproc.contourArea(c)/r.area();
                    if(r.y+r.height*.5<input.rows()*.30 || Math.min(r.width,r.height)<10 ||
                            ratio<=.74 || ratio>=1.32 || fill<=.48 || fill>=.91) continue;
                    if((best==null || r.area()>best.area()) && accepts(input,r)) best=r;
                }
                if(best==null) last=new Target(now,0,0,0);
                else {
                    int x=best.x+best.width/2-input.cols()/2;
                    Target prev=last;
                    boolean same=prev.width>0 && now-prev.time<200000000L &&
                            Math.abs(x-prev.x)<35 && Math.abs(best.width-prev.width)<Math.max(10,prev.width*.35);
                    last=new Target(now,x,best.width,same?prev.streak+1:1);
                    Imgproc.rectangle(input,best.tl(),best.br(),new Scalar(0,255,0),2);
                }
                return input;
            } finally {
                for(MatOfPoint c:contours)c.release();
                hsv.release(); mask.release(); hier.release();
            }
        }
    }

    @Override public void runOpMode(){
        android.content.Context ctx=hardwareMap.appContext;
        File file=new File(ctx.getCacheDir(),"field.xml");
        try(InputStream in=ctx.getAssets().open("field.xml");OutputStream out=new FileOutputStream(file)){
            byte[] buf=new byte[8192]; int n;
            while((n=in.read(buf))!=-1)out.write(buf,0,n);
        }catch(IOException e){throw new IllegalStateException(e);}
        int id=ctx.getResources().getIdentifier("cameraMonitorViewId","id",ctx.getPackageName());
        OpenCvWebcam cam=OpenCvCameraFactory.getInstance().createWebcam(hardwareMap.get(WebcamName.class,"Webcam 1"),id);
        Follower drive=ENABLE_DRIVE?Constants.createFollower(hardwareMap):null;
        try {
            Pipeline pipeline=new Pipeline(file.getAbsolutePath());
            cam.setPipeline(pipeline);
            cam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener(){
                public void onOpened(){if(!closing)cam.startStreaming(640,480,OpenCvCameraRotation.UPRIGHT);}
                public void onError(int code){error=code;}
            });
            telemetry.addData("Motors enabled",ENABLE_DRIVE);telemetry.update();
            waitForStart();
            if(isStopRequested())return;
            if(drive!=null){drive.startTeleopDrive(true);drive.setMaxPower(.25);}
            long start=0;boolean locked=false;
            while(opModeIsActive()){
                Target t=pipeline.last;
                long now=System.nanoTime();
                boolean fresh=error==0 && now-t.time<200000000L && t.streak>=3;
                if(!gamepad1.a){start=0;locked=false;}
                else {
                    if(start==0)start=now;
                    if(now-start>3000000000L || t.width>=STOP_WIDTH || gamepad1.b)locked=true;
                }
                double turn=0,forward=0;
                if(gamepad1.a && !locked && fresh){
                    turn=Math.abs(t.x)<12?0:Math.max(-.18,Math.min(.18,-t.x*.0018));
                    if(Math.abs(t.x)<32)forward=.15;
                }
                if(drive!=null){
                    drive.setTeleOpDrive(forward,0,turn,true);
                    drive.update();
                }
                telemetry.addData("Drive enabled",ENABLE_DRIVE);
                telemetry.addData("Camera error",error);
                telemetry.addData("x / width / streak","%d / %d / %d",t.x,t.width,t.streak);
                telemetry.addData("forward / turn","%.2f / %.2f",forward,turn);
                telemetry.addData("Release A to reset",locked);
                telemetry.update();idle();
            }
        } finally {
            closing=true;
            if(drive!=null){drive.setTeleOpDrive(0,0,0,true);drive.update();drive.breakFollowing();}
            cam.closeCameraDevice();
        }
    }
}
