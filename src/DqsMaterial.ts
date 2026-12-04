import type { Material } from 'three';

const functions = `
#ifdef USE_SKINNING
vec4 mwQuat(mat3 m) {
  float t=m[0][0]+m[1][1]+m[2][2]; vec4 q; float s;
  if(t>0.0){s=2.0*sqrt(t+1.0); q=vec4((m[1][2]-m[2][1])/s,(m[2][0]-m[0][2])/s,(m[0][1]-m[1][0])/s,0.25*s);}
  else if(m[0][0]>=m[1][1] && m[0][0]>=m[2][2]){s=2.0*sqrt(1.0+m[0][0]-m[1][1]-m[2][2]);q=vec4(.25*s,(m[1][0]+m[0][1])/s,(m[2][0]+m[0][2])/s,(m[1][2]-m[2][1])/s);}
  else if(m[1][1]>=m[2][2]){s=2.0*sqrt(1.0+m[1][1]-m[0][0]-m[2][2]);q=vec4((m[1][0]+m[0][1])/s,.25*s,(m[2][1]+m[1][2])/s,(m[2][0]-m[0][2])/s);}
  else{s=2.0*sqrt(1.0+m[2][2]-m[0][0]-m[1][1]);q=vec4((m[2][0]+m[0][2])/s,(m[2][1]+m[1][2])/s,.25*s,(m[0][1]-m[1][0])/s);}
  return normalize(q);
}
vec3 mwRotate(vec4 q, vec3 v){return v+2.0*cross(q.xyz,cross(q.xyz,v)+q.w*v);}
#endif`;
const blend = `
#ifdef USE_SKINNING
vec4 mwReal=vec4(0.0), mwDual=vec4(0.0), mwRef=vec4(0.0);
for(int k=0;k<4;k++){
  float w=skinWeight[k]; if(w<=0.0)continue;
  mat4 m=getBoneMatrix(skinIndex[k]); vec4 q=mwQuat(mat3(m)); vec3 t=m[3].xyz;
  if(dot(mwRef,mwRef)==0.0)mwRef=q;
  if(dot(mwRef,q)<0.0)w=-w;
  mwReal+=w*q; mwDual+=.5*w*vec4(t*q.w+cross(t,q.xyz),-dot(t,q.xyz));
}
float mwLength=length(mwReal);
if(mwLength>1e-8){mwReal/=mwLength;mwDual/=mwLength;mwDual-=dot(mwReal,mwDual)*mwReal;}
else{mwReal=vec4(0,0,0,1);mwDual=vec4(0);}
vec3 mwTranslation=2.0*(mwReal.w*mwDual.xyz-mwDual.w*mwReal.xyz+cross(mwReal.xyz,mwDual.xyz));
#endif`;
const normal = `
#ifdef USE_SKINNING
objectNormal = mat3(bindMatrixInverse)*mwRotate(mwReal,mat3(bindMatrix)*objectNormal);
#ifdef USE_TANGENT
objectTangent = mat3(bindMatrixInverse)*mwRotate(mwReal,mat3(bindMatrix)*objectTangent);
#endif
#endif`;
const vertex = `
#ifdef USE_SKINNING
transformed=(bindMatrixInverse*vec4(mwRotate(mwReal,(bindMatrix*vec4(transformed,1.)).xyz)+mwTranslation,1.)).xyz;
#endif`;

/** Install rigid-bone DQS on a Three WebGL material. Supply separately patched depth/distance materials when casting shadows. */
export function enableDualQuaternionSkinning<T extends Material>(material: T): T {
  if (patched.has(material)) return material;
  const previous = material.onBeforeCompile,
    key = material.customProgramCacheKey.bind(material);
  const oldKey = key();
  material.onBeforeCompile = function (shader, renderer) {
    previous.call(this, shader, renderer);
    shader.vertexShader = shader.vertexShader
      .replace('#include <skinning_pars_vertex>', '#include <skinning_pars_vertex>\n' + functions)
      .replace('#include <skinbase_vertex>', blend)
      .replace('#include <skinnormal_vertex>', normal)
      .replace('#include <skinning_vertex>', vertex);
  };
  material.customProgramCacheKey = () => oldKey + '|rigid-dqs-v1';
  material.needsUpdate = true;
  patched.add(material);
  return material;
}
const patched = new WeakSet<Material>();
