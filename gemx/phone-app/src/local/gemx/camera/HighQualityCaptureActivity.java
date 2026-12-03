package local.gemx.camera;

import android.app.Activity;
import android.os.*;
import android.content.Context;
import android.graphics.SurfaceTexture;
import android.hardware.*;
import android.hardware.camera2.*;
import android.hardware.camera2.params.StreamConfigurationMap;
import android.media.MediaRecorder;
import android.util.Range;
import android.util.Size;
import android.view.*;
import android.widget.*;
import java.io.*;
import java.net.*;
import java.util.*;
import java.util.zip.*;
import org.json.JSONObject;

public class HighQualityCaptureActivity extends Activity implements SensorEventListener {
    TextureView preview;
    TextView status;
    Button recordButton, uploadButton;
    CheckBox lowerMode;
    volatile boolean freezeLower=false;
    HandlerThread cameraThread;
    Handler background;
    CameraDevice camera;
    CameraCaptureSession session;
    MediaRecorder recorder;
    Size size;
    Range<Integer> fpsRange;
    String cameraId, endpoint;
    int orientation=90;
    boolean highSpeed=false, recording=false, configuring=false, opening=false;
    volatile boolean resumed=false;
    File videoFile, imuFile, captureFile, archiveFile;
    SensorManager sensors;
    Sensor rotationSensor;
    final Object imuLock=new Object();
    BufferedWriter imuWriter;
    float[] referenceRotation;
    volatile long startedNanos;

    public void onCreate(Bundle saved) {
        super.onCreate(saved);
        endpoint=getIntent().getStringExtra("endpoint");
        cameraThread=new HandlerThread("gemx-high-speed-camera");cameraThread.start();background=new Handler(cameraThread.getLooper());
        sensors=(SensorManager)getSystemService(SENSOR_SERVICE);
        rotationSensor=sensors.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR);
        if(rotationSensor==null)rotationSensor=sensors.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR);
        LinearLayout layout=new LinearLayout(this);layout.setOrientation(1);layout.setPadding(16,16,16,16);
        status=new TextView(this);status.setText("高精度录制 · 正在读取相机支持的帧率");layout.addView(status);
        preview=new TextureView(this);layout.addView(preview,new LinearLayout.LayoutParams(-1,0,1));
        lowerMode=new CheckBox(this);lowerMode.setText("下半身不动 · 仅上身跟随");freezeLower=getSharedPreferences("gemx_modes",0).getBoolean("freeze_lower",false);lowerMode.setChecked(freezeLower);lowerMode.setOnCheckedChangeListener((button,checked)->{freezeLower=checked;getSharedPreferences("gemx_modes",0).edit().putBoolean("freeze_lower",checked).apply();});layout.addView(lowerMode);
        recordButton=new Button(this);recordButton.setText("开始录制 · 30 fps");recordButton.setEnabled(false);layout.addView(recordButton);
        uploadButton=new Button(this);uploadButton.setText("上传最近录制并离线重建");uploadButton.setEnabled(false);layout.addView(uploadButton);
        recordButton.setOnClickListener(v->{recordButton.setEnabled(false);background.post(()->{if(recording)stopRecording(true);else startRecording();});});
        uploadButton.setOnClickListener(v->upload());
        setContentView(layout);
        File pendingRoot=new File(getFilesDir(),"high-quality");File[] pending=pendingRoot.listFiles();
        if(pending!=null){Arrays.sort(pending,(a,b)->Long.compare(b.lastModified(),a.lastModified()));for(File folder:pending){File video=new File(folder,"video.mp4");if(video.isFile()&&video.length()>0){videoFile=video;imuFile=new File(folder,"imu.csv");captureFile=new File(folder,"capture.json");archiveFile=new File(folder,"capture.zip");uploadButton.setEnabled(true);break;}}}
        preview.setSurfaceTextureListener(new TextureView.SurfaceTextureListener(){
            public void onSurfaceTextureAvailable(SurfaceTexture texture,int width,int height){openCamera();}
            public void onSurfaceTextureSizeChanged(SurfaceTexture texture,int width,int height){}
            public boolean onSurfaceTextureDestroyed(SurfaceTexture texture){closeCamera();return true;}
            public void onSurfaceTextureUpdated(SurfaceTexture texture){}
        });
    }
    void message(String value){runOnUiThread(()->status.setText(value));}
    void selectCamera() throws Exception {
        CameraManager manager=(CameraManager)getSystemService(CAMERA_SERVICE);
        for(String id:manager.getCameraIdList()){
            CameraCharacteristics characteristics=manager.getCameraCharacteristics(id);
            if(characteristics.get(CameraCharacteristics.LENS_FACING)!=CameraCharacteristics.LENS_FACING_BACK)continue;
            cameraId=id;orientation=characteristics.get(CameraCharacteristics.SENSOR_ORIENTATION);
            StreamConfigurationMap map=characteristics.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP);
            size=new Size(1920,1080);
            boolean supported=false;
            for(Size candidate:map.getOutputSizes(MediaRecorder.class))if(candidate.equals(size))supported=true;
            if(!supported)size=map.getOutputSizes(MediaRecorder.class)[0];
            fpsRange=new Range<Integer>(30,30);
            boolean fixed30=false;
            for(Range<Integer> range:characteristics.get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES)){
                if(range.getLower()==30&&range.getUpper()==30){fpsRange=range;fixed30=true;break;}
            }
            if(!fixed30)throw new IOException("相机未提供固定 30 fps 录制模式");
            highSpeed=false;
            return;
        }
        throw new IOException("未找到后置相机");
    }
    String profile(){return size.getWidth()+"×"+size.getHeight()+" / "+fpsRange.getUpper()+" fps";}
    void openCamera(){background.post(()->{
        if(!resumed||opening||camera!=null)return;opening=true;
        try{
            selectCamera();
            CameraManager manager=(CameraManager)getSystemService(CAMERA_SERVICE);
            manager.openCamera(cameraId,new CameraDevice.StateCallback(){
                public void onOpened(CameraDevice device){opening=false;if(!resumed){device.close();return;}camera=device;createPreview();}
                public void onDisconnected(CameraDevice device){device.close();camera=null;message("相机已断开，已录视频保留在手机");}
                public void onError(CameraDevice device,int error){device.close();camera=null;message("相机错误 "+error);}
            },background);
        }catch(Exception error){opening=false;message(error.toString());}
    });}
    Surface previewSurface(){SurfaceTexture texture=preview.getSurfaceTexture();texture.setDefaultBufferSize(size.getWidth(),size.getHeight());return new Surface(texture);}
    void createPreview(){
        if(!resumed||camera==null||!preview.isAvailable())return;
        try{
            Surface surface=previewSurface();
            camera.createCaptureSession(Arrays.asList(surface),new CameraCaptureSession.StateCallback(){
                public void onConfigured(CameraCaptureSession value){
                    if(!resumed||camera==null){value.close();return;}
                    session=value;
                    try{CaptureRequest.Builder request=camera.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW);request.addTarget(surface);value.setRepeatingRequest(request.build(),null,background);runOnUiThread(()->{recordButton.setEnabled(true);recordButton.setText("开始录制 · 30 fps");});message("高精度模式 · "+profile()+"\n视频先存手机，停止后上传，电脑逐帧处理");}
                    catch(Exception error){message(error.toString());}
                }
                public void onConfigureFailed(CameraCaptureSession value){message("预览配置失败");}
            },background);
        }catch(Exception error){message(error.toString());}
    }
    void startRecording(){
        if(camera==null||configuring)return;
        configuring=true;
        try{
            if(session!=null){session.close();session=null;}
            File folder=new File(getFilesDir(),"high-quality/"+UUID.randomUUID());folder.mkdirs();
            videoFile=new File(folder,"video.mp4");imuFile=new File(folder,"imu.csv");captureFile=new File(folder,"capture.json");archiveFile=new File(folder,"capture.zip");
            JSONObject metadata=new JSONObject();metadata.put("width",size.getWidth());metadata.put("height",size.getHeight());metadata.put("target_fps",fpsRange.getUpper());metadata.put("rotation",orientation);metadata.put("mode","high_quality");metadata.put("freeze_lower",freezeLower);metadata.put("high_speed_session",highSpeed);
            try(FileOutputStream out=new FileOutputStream(captureFile)){out.write(metadata.toString().getBytes("UTF-8"));}
            recorder=new MediaRecorder();recorder.setVideoSource(MediaRecorder.VideoSource.SURFACE);recorder.setOutputFormat(MediaRecorder.OutputFormat.MPEG_4);recorder.setOutputFile(videoFile.getAbsolutePath());recorder.setVideoEncodingBitRate(40000000);recorder.setVideoFrameRate(fpsRange.getUpper());recorder.setVideoSize(size.getWidth(),size.getHeight());recorder.setVideoEncoder(MediaRecorder.VideoEncoder.H264);recorder.setOrientationHint(orientation);recorder.prepare();
            Surface display=previewSurface(),encoder=recorder.getSurface();
            CameraCaptureSession.StateCallback callback=new CameraCaptureSession.StateCallback(){
                public void onConfigured(CameraCaptureSession value){
                    if(!resumed||camera==null){value.close();return;}
                    session=value;
                    try{
                        CaptureRequest.Builder request=camera.createCaptureRequest(CameraDevice.TEMPLATE_RECORD);request.addTarget(display);request.addTarget(encoder);request.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE,fpsRange);
                        if(highSpeed){CameraConstrainedHighSpeedCaptureSession high=(CameraConstrainedHighSpeedCaptureSession)value;high.setRepeatingBurst(high.createHighSpeedRequestList(request.build()),null,background);}
                        else value.setRepeatingRequest(request.build(),null,background);
                        synchronized(imuLock){referenceRotation=null;imuWriter=new BufferedWriter(new FileWriter(imuFile));startedNanos=SystemClock.elapsedRealtimeNanos();}
                        recorder.start();recording=true;configuring=false;
                        message("正在录制 · "+profile()+"\n本机保存原视频与姿态数据");runOnUiThread(()->{recordButton.setEnabled(true);recordButton.setText("停止并上传");uploadButton.setEnabled(false);lowerMode.setEnabled(false);});
                    }catch(Exception error){recordingFailed(error);}
                }
                public void onConfigureFailed(CameraCaptureSession value){recordingFailed(new IOException("相机拒绝 "+profile()+" 配置，请返回后重试"));}
            };
            if(highSpeed)camera.createConstrainedHighSpeedCaptureSession(Arrays.asList(display,encoder),callback,background);
            else camera.createCaptureSession(Arrays.asList(display,encoder),callback,background);
        }catch(Exception error){recordingFailed(error);}
    }
    void recordingFailed(Exception error){
        configuring=false;recording=false;
        synchronized(imuLock){try{if(imuWriter!=null)imuWriter.close();}catch(Exception ignored){}imuWriter=null;}
        if(recorder!=null){recorder.release();recorder=null;}
        message(error.toString());runOnUiThread(()->recordButton.setEnabled(true));
    }
    void stopRecording(boolean send){
        if(!recording)return;
        recording=false;
        try{
            if(session!=null){session.stopRepeating();session.abortCaptures();session.close();session=null;}
            recorder.stop();recorder.release();recorder=null;
            synchronized(imuLock){if(imuWriter!=null)imuWriter.close();imuWriter=null;}
            createPreview();runOnUiThread(()->{uploadButton.setEnabled(true);lowerMode.setEnabled(true);});
            if(send)runOnUiThread(()->upload());
        }catch(Exception error){recordingFailed(error);}
    }
    void upload(){
        if(videoFile==null||!videoFile.exists())return;
        uploadButton.setEnabled(false);recordButton.setEnabled(false);
        new Thread(()->{
            HttpURLConnection connection=null;
            try{
                message("正在打包原视频，保留手机副本…");
                try(ZipOutputStream zip=new ZipOutputStream(new FileOutputStream(archiveFile))){zip.setLevel(0);byte[] buffer=new byte[262144];for(File file:new File[]{videoFile,imuFile,captureFile}){zip.putNextEntry(new ZipEntry(file.getName()));try(InputStream in=new FileInputStream(file)){int count;while((count=in.read(buffer))!=-1)zip.write(buffer,0,count);}zip.closeEntry();}}
                connection=(HttpURLConnection)new URL(endpoint.replaceAll("/+$","")+"/record/upload").openConnection();connection.setRequestMethod("POST");connection.setDoOutput(true);connection.setConnectTimeout(15000);connection.setReadTimeout(60000);connection.setFixedLengthStreamingMode(archiveFile.length());connection.setRequestProperty("Content-Type","application/zip");connection.setRequestProperty("X-Capture-Id",videoFile.getParentFile().getName());
                try(InputStream in=new FileInputStream(archiveFile);OutputStream out=connection.getOutputStream()){byte[] buffer=new byte[262144];int count;long sent=0,last=0;while((count=in.read(buffer))!=-1){out.write(buffer,0,count);sent+=count;if(sent-last>4*1024*1024){last=sent;message("上传原视频 "+(sent*100/archiveFile.length())+"%");}}}
                if(connection.getResponseCode()!=202)throw new IOException("上传失败 HTTP "+connection.getResponseCode());
                message("原视频已上传，电脑正在离线逐帧重建。完成后在四个角色的动作时间轴选择这段录制。");
            }catch(Exception error){message(error.toString()+"\n手机副本已保留，可重试上传。");}
            finally{if(connection!=null)connection.disconnect();runOnUiThread(()->{uploadButton.setEnabled(true);recordButton.setEnabled(true);});}
        },"gemx-high-quality-upload").start();
    }
    public void onSensorChanged(SensorEvent event){
        synchronized(imuLock){
            if(imuWriter==null)return;
            float[] rotation=new float[9];SensorManager.getRotationMatrixFromVector(rotation,event.values);
            if(referenceRotation==null){float x=rotation[0],y=rotation[3],length=(float)Math.sqrt(x*x+y*y);if(length<.1f){x=-rotation[5];y=rotation[2];length=(float)Math.sqrt(x*x+y*y);}if(length<.001f)return;x/=length;y/=length;referenceRotation=new float[]{x,0,y,y,0,-x,0,1,0};}
            StringBuilder line=new StringBuilder(Double.toString((event.timestamp-startedNanos)/1e9));float[] sign={1,-1,-1};
            for(int row=0;row<3;row++)for(int col=0;col<3;col++){float entry=0;for(int k=0;k<3;k++)entry+=referenceRotation[k*3+row]*rotation[k*3+col];line.append(',').append(entry*sign[row]*sign[col]);}
            try{imuWriter.write(line.toString());imuWriter.newLine();}catch(IOException error){message("姿态写入失败 "+error.getMessage());}
        }
    }
    public void onAccuracyChanged(Sensor sensor,int accuracy){}
    void closeCamera(){if(recording)stopRecording(false);if(session!=null){session.close();session=null;}if(camera!=null){camera.close();camera=null;}}
    public void onResume(){super.onResume();resumed=true;if(rotationSensor!=null)sensors.registerListener(this,rotationSensor,SensorManager.SENSOR_DELAY_GAME,background);if(preview.isAvailable())openCamera();}
    public void onPause(){super.onPause();resumed=false;sensors.unregisterListener(this);closeCamera();}
    public void onDestroy(){super.onDestroy();cameraThread.quitSafely();}
}
