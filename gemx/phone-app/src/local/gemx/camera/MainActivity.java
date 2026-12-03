package local.gemx.camera;
import android.app.*;
import android.os.*;
import android.Manifest;
import android.content.pm.PackageManager;
import android.hardware.Camera;
import android.graphics.*;
import android.view.*;
import android.widget.*;
import java.io.*;
import java.net.*;
import org.json.*;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;

public class MainActivity extends Activity implements SurfaceHolder.Callback, SensorEventListener {
 Camera camera;
 SensorManager sensors;
 Sensor rotationSensor;
 final Object sensorLock=new Object();
 float[] deviceRotation,referenceRotation;
 long rotationTimestamp;
 String calibrationId=java.util.UUID.randomUUID().toString();
 String latestRotationHeader="",latestCalibrationId="";
 SurfaceView preview;
 FrameOverlay output;
 long frameSequence=0;
 EditText endpoint;
 TextView status;
 Button toggle;
 volatile boolean freezeLower=false;
 CheckBox lowerMode;
 boolean latestFreezeLower=false;
 Button recordButton;
 boolean recording=false;
 volatile boolean running=false;
 volatile int session=0;
 final Object captureLock=new Object();
 byte[] latestCapture;
 long latestCapturedAt,latestFrameId;
 Handler handler=new Handler();
 public void onCreate(Bundle saved){
  super.onCreate(saved);
  sensors=(SensorManager)getSystemService(SENSOR_SERVICE);
  rotationSensor=sensors.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR);
  if(rotationSensor==null)rotationSensor=sensors.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR);
  LinearLayout layout=new LinearLayout(this);layout.setOrientation(1);layout.setPadding(16,16,16,16);
  endpoint=new EditText(this);endpoint.setSingleLine();endpoint.setText(getPreferences(0).getString("usb_endpoint","http://127.0.0.1:7867"));layout.addView(endpoint);
  FrameLayout frame=new FrameLayout(this);layout.addView(frame,new LinearLayout.LayoutParams(-1,0,1));
  preview=new SurfaceView(this);preview.getHolder().addCallback(this);frame.addView(preview,new FrameLayout.LayoutParams(-1,-1));
  output=new FrameOverlay();output.setBackgroundColor(Color.BLACK);output.setVisibility(View.GONE);frame.addView(output,new FrameLayout.LayoutParams(-1,-1));
  toggle=new Button(this);toggle.setText("开始实时重建");layout.addView(toggle);
  lowerMode=new CheckBox(this);lowerMode.setText("下半身不动 · 仅上身跟随");
  freezeLower=getSharedPreferences("gemx_modes",0).getBoolean("freeze_lower",false);lowerMode.setChecked(freezeLower);
  lowerMode.setOnCheckedChangeListener((button,checked)->{freezeLower=checked;getSharedPreferences("gemx_modes",0).edit().putBoolean("freeze_lower",checked).apply();});layout.addView(lowerMode);
  Button highQuality=new Button(this);highQuality.setText("高精度录制 · 1080p / 30 fps");layout.addView(highQuality);
  highQuality.setOnClickListener(v->{stop();android.content.Intent intent=new android.content.Intent(this,HighQualityCaptureActivity.class);intent.putExtra("endpoint",endpoint.getText().toString().trim());startActivity(intent);});
  recordButton=new Button(this);recordButton.setText("开始录制");layout.addView(recordButton);
  recordButton.setOnClickListener(v->{if(!recording&&!running){status.setText("请先开始实时重建");return;}setRecording(!recording);});
  Button resetHeading=new Button(this);resetHeading.setText("重置朝向");layout.addView(resetHeading);
  resetHeading.setOnClickListener(v->resetHeading());
  status=new TextView(this);status.setText(rotationSensor!=null?"姿态补偿已启用，开始时记录手机朝向。":"手机缺少姿态传感器，保持相机固定。");layout.addView(status);
  toggle.setOnClickListener(v->{if(running){stop();return;}if(camera==null){status.setText("等待相机权限");return;}resetHeading();running=true;toggle.setText("停止实时重建");getPreferences(0).edit().putString("usb_endpoint",endpoint.getText().toString().trim()).apply();next(++session);});
  setContentView(layout);
  if(checkSelfPermission(Manifest.permission.CAMERA)!=PackageManager.PERMISSION_GRANTED)requestPermissions(new String[]{Manifest.permission.CAMERA},1);
 }
 void start(){
  if(camera!=null||!preview.getHolder().getSurface().isValid()||checkSelfPermission(Manifest.permission.CAMERA)!=PackageManager.PERMISSION_GRANTED)return;
  try{camera=Camera.open();camera.setDisplayOrientation(90);Camera.Parameters p=camera.getParameters();Camera.Size best=null;for(Camera.Size s:p.getSupportedPreviewSizes())if(s.width>=640&&(best==null||s.width*s.height<best.width*best.height))best=s;if(best!=null)p.setPreviewSize(best.width,best.height);p.setPreviewFormat(ImageFormat.NV21);if(p.getSupportedFocusModes().contains(Camera.Parameters.FOCUS_MODE_CONTINUOUS_VIDEO))p.setFocusMode(Camera.Parameters.FOCUS_MODE_CONTINUOUS_VIDEO);camera.setParameters(p);camera.setPreviewDisplay(preview.getHolder());camera.startPreview();}catch(Exception e){status.setText(e.toString());release();}
 }
 void stop(){if(recording)setRecording(false);running=false;++session;if(camera!=null)camera.setPreviewCallbackWithBuffer(null);synchronized(captureLock){latestCapture=null;captureLock.notifyAll();}output.clear();output.setVisibility(View.GONE);toggle.setText("开始实时重建");}
 void release(){if(camera!=null){camera.release();camera=null;}}
 void next(int token){
  if(!running||token!=session||camera==null)return;
  final String address=endpoint.getText().toString().trim().replaceAll("/+$","");
  final Camera.Size size=camera.getParameters().getPreviewSize();
  synchronized(captureLock){latestCapture=null;}
  camera.setPreviewCallbackWithBuffer((bytes,c)->{
   if(bytes==null)return;
   if(running&&token==session){
    synchronized(captureLock){
     latestCapture=bytes.clone();latestCapturedAt=SystemClock.uptimeMillis();latestFrameId=++frameSequence;latestFreezeLower=freezeLower;latestRotationHeader=rotationHeader();latestCalibrationId=calibrationId;captureLock.notifyAll();
    }
    c.addCallbackBuffer(bytes);
   }
  });
  int bufferSize=size.width*size.height*3/2;
  camera.addCallbackBuffer(new byte[bufferSize]);camera.addCallbackBuffer(new byte[bufferSize]);
  new Thread(()->{
   while(running&&token==session){
    final byte[] bytes;final long capturedAt,frameId;final String cameraRotation,calibration;final boolean frameFreezeLower;
    synchronized(captureLock){
     while(latestCapture==null&&running&&token==session){try{captureLock.wait();}catch(InterruptedException e){return;}}
     if(!running||token!=session)return;
     bytes=latestCapture;capturedAt=latestCapturedAt;frameId=latestFrameId;cameraRotation=latestRotationHeader;frameFreezeLower=latestFreezeLower;calibration=latestCalibrationId;latestCapture=null;
    }
   HttpURLConnection conn=null;
   try{
    ByteArrayOutputStream raw=new ByteArrayOutputStream();new YuvImage(bytes,ImageFormat.NV21,size.width,size.height,null).compressToJpeg(new Rect(0,0,size.width,size.height),70,raw);
    byte[] data=raw.toByteArray();Bitmap landscape=BitmapFactory.decodeByteArray(data,0,data.length);Matrix rotation=new Matrix();rotation.postRotate(90);Bitmap portrait=Bitmap.createBitmap(landscape,0,0,landscape.getWidth(),landscape.getHeight(),rotation,true);landscape.recycle();
    conn=(HttpURLConnection)new URL(address+"/frame").openConnection();conn.setRequestMethod("POST");conn.setDoOutput(true);conn.setConnectTimeout(10000);conn.setReadTimeout(180000);conn.setFixedLengthStreamingMode(data.length);conn.setRequestProperty("Content-Type","image/jpeg");conn.setRequestProperty("X-Frame-Id",Long.toString(frameId));conn.setRequestProperty("X-Rotate","90");conn.setRequestProperty("X-Freeze-Lower",frameFreezeLower?"1":"0");conn.setRequestProperty("X-Calibration-Id",calibration);if(!cameraRotation.isEmpty())conn.setRequestProperty("X-Camera-Rotation",cameraRotation);try(OutputStream out=conn.getOutputStream()){out.write(data);}
    if(conn.getResponseCode()!=200){ByteArrayOutputStream error=new ByteArrayOutputStream();try(InputStream in=conn.getErrorStream()){byte[] b=new byte[4096];int n;if(in!=null)while((n=in.read(b))!=-1)error.write(b,0,n);}throw new IOException(error.toString("UTF-8"));}
    JSONObject result;
    try(InputStream in=conn.getInputStream()){
     ByteArrayOutputStream body=new ByteArrayOutputStream();byte[] buffer=new byte[16384];int count;
     while((count=in.read(buffer))!=-1)body.write(buffer,0,count);
     result=new JSONObject(body.toString("UTF-8"));
    }
    if(!Long.toString(frameId).equals(result.getString("frame_id")))throw new IOException("帧编号不匹配");
    queueDisplay(portrait,result,token,frameId,capturedAt);


   }catch(Exception e){runOnUiThread(()->{if(token!=session)return;stop();status.setText("连接失败 · "+e.getMessage()+"\n确认电脑地址后重新开始");});}
   finally{if(conn!=null)conn.disconnect();}
   }
  },"gemx-frame-worker").start();
 }
 final Object displayLock=new Object();
 Bitmap pendingBitmap;
 JSONObject pendingResult;
 int pendingSession;
 long pendingId,pendingCapturedAt;
 boolean displayScheduled=false;
 void queueDisplay(Bitmap bitmap,JSONObject result,int token,long id,long capturedAt){
  synchronized(displayLock){
   if(pendingBitmap!=null)pendingBitmap.recycle();
   pendingBitmap=bitmap;pendingResult=result;pendingSession=token;pendingId=id;pendingCapturedAt=capturedAt;
   if(displayScheduled)return;
   displayScheduled=true;
  }
  handler.post(()->{
   Bitmap image;JSONObject response;int renderSession;long frameId,captured;
   synchronized(displayLock){
    image=pendingBitmap;response=pendingResult;renderSession=pendingSession;frameId=pendingId;captured=pendingCapturedAt;
    pendingBitmap=null;pendingResult=null;displayScheduled=false;
   }
   if(renderSession!=session||frameId<=output.displayedFrame){image.recycle();return;}
   output.displayedFrame=frameId;output.setVisibility(View.VISIBLE);output.show(image,response);
   status.setText((recording?"录制中 · ":"")+(response.optBoolean("detected")?"同帧网格叠加":"未检测到人体")+" · 推理 "+response.optInt("elapsed_ms")+" ms · 端到端 "+(SystemClock.uptimeMillis()-captured)+" ms");
  });
 }
 class FrameOverlay extends View {
  final Paint paint=new Paint(Paint.ANTI_ALIAS_FLAG);
  final Path triangles=new Path();
  Bitmap frame;
  long displayedFrame=-1;
  FrameOverlay(){super(MainActivity.this);}
  void clear(){if(frame!=null){frame.recycle();frame=null;}triangles.reset();invalidate();}
  void show(Bitmap image,JSONObject result){
   if(frame!=null)frame.recycle();frame=image;triangles.reset();
   JSONArray points=result.optJSONArray("pixels"),faces=result.optJSONArray("overlay_faces");
   if(points!=null&&faces!=null){
    for(int i=0;i<faces.length();i++){
     JSONArray face=faces.optJSONArray(i);if(face==null||face.length()!=3)continue;
     for(int j=0;j<3;j++){
      JSONArray point=points.optJSONArray(face.optInt(j));if(point==null)continue;
      float x=(float)point.optDouble(0),y=(float)point.optDouble(1);
      if(j==0)triangles.moveTo(x,y);else triangles.lineTo(x,y);
     }
     triangles.close();
    }
   }
   invalidate();
  }
  protected void onDraw(Canvas canvas){
   super.onDraw(canvas);if(frame==null)return;
   float scale=Math.min((float)getWidth()/frame.getWidth(),(float)getHeight()/frame.getHeight());
   float left=(getWidth()-frame.getWidth()*scale)/2,top=(getHeight()-frame.getHeight()*scale)/2;
   canvas.save();canvas.translate(left,top);canvas.scale(scale,scale);canvas.clipRect(0,0,frame.getWidth(),frame.getHeight());
   paint.setStyle(Paint.Style.FILL);paint.setAlpha(255);canvas.drawBitmap(frame,0,0,paint);
   paint.setColor(0x6630e8c0);canvas.drawPath(triangles,paint);
   paint.setStyle(Paint.Style.STROKE);paint.setStrokeWidth(0.6f);paint.setColor(0xaa70ffe0);canvas.drawPath(triangles,paint);canvas.restore();
  }
 }
 void setRecording(boolean enabled){
  final String address=endpoint.getText().toString().trim().replaceAll("/+$","");recordButton.setEnabled(false);
  new Thread(()->{
   HttpURLConnection connection=null;
   try{
    connection=(HttpURLConnection)new URL(address+(enabled?"/record/start":"/record/stop")).openConnection();connection.setRequestMethod("POST");connection.setDoOutput(true);connection.setConnectTimeout(5000);connection.setReadTimeout(15000);connection.setFixedLengthStreamingMode(2);connection.setRequestProperty("Content-Type","application/json");try(OutputStream out=connection.getOutputStream()){out.write("{}".getBytes("UTF-8"));}
    if(connection.getResponseCode()!=200)throw new IOException("录制请求失败 HTTP "+connection.getResponseCode());
    runOnUiThread(()->{recording=enabled;recordButton.setText(enabled?"停止录制":"开始录制");status.setText(enabled?"录制中，视频和动作保存在电脑":"录制已停止，电脑素材页可播放和剪辑");});
   }catch(Exception error){runOnUiThread(()->status.setText(error.getMessage()));}
   finally{if(connection!=null)connection.disconnect();runOnUiThread(()->recordButton.setEnabled(true));}
  },"gemx-record-control").start();
 }
 void resetHeading(){synchronized(sensorLock){referenceRotation=null;calibrationId=java.util.UUID.randomUUID().toString();}}
 public void onSensorChanged(SensorEvent event){
  float[] matrix=new float[9];SensorManager.getRotationMatrixFromVector(matrix,event.values);
  synchronized(sensorLock){deviceRotation=matrix;rotationTimestamp=event.timestamp;}
 }
 public void onAccuracyChanged(Sensor sensor,int accuracy){}
 String rotationHeader(){
  synchronized(sensorLock){
   if(deviceRotation==null||SystemClock.elapsedRealtimeNanos()-rotationTimestamp>150000000L)return "";
   if(referenceRotation==null){
    // World Z is up. Keep the starting heading while leveling the reference to gravity.
    float x=deviceRotation[0],y=deviceRotation[3];
    float length=(float)Math.sqrt(x*x+y*y);
    if(length<0.1f){x=-deviceRotation[5];y=deviceRotation[2];length=(float)Math.sqrt(x*x+y*y);}
    if(length<0.001f)return "";
    x/=length;y/=length;
    referenceRotation=new float[]{x,0,y,y,0,-x,0,1,0};
   }
   StringBuilder value=new StringBuilder();
   // Android device axes -> portrait back-camera axes, x right / y down / z forward.
   float[] sign={1,-1,-1};
   for(int row=0;row<3;row++)for(int col=0;col<3;col++){
    float entry=0;for(int k=0;k<3;k++)entry+=referenceRotation[k*3+row]*deviceRotation[k*3+col];
    if(value.length()>0)value.append(',');value.append(entry*sign[row]*sign[col]);
   }
   return value.toString();
  }
 }
 public void onRequestPermissionsResult(int r,String[] p,int[] g){super.onRequestPermissionsResult(r,p,g);start();}
 public void surfaceCreated(SurfaceHolder h){start();}public void surfaceChanged(SurfaceHolder h,int f,int w,int z){}public void surfaceDestroyed(SurfaceHolder h){stop();release();}
 public void onResume(){super.onResume();if(lowerMode!=null)lowerMode.setChecked(getSharedPreferences("gemx_modes",0).getBoolean("freeze_lower",false));if(rotationSensor!=null)sensors.registerListener(this,rotationSensor,SensorManager.SENSOR_DELAY_GAME);start();}public void onPause(){super.onPause();sensors.unregisterListener(this);stop();release();}
}
